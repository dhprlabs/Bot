import React, { useState, useEffect, useRef } from "react";
import {
  Target,
  Play,
  Square,
  UserPlus,
  Camera,
  Upload,
  Trash2,
  RefreshCw,
  RotateCcw,
  Video,
  Layers,
  SlidersHorizontal,
  CheckCircle2,
  AlertCircle,
  Terminal,
  X,
  Home,
} from "lucide-react";
import NavParamsCard from "./NavParamsCard.jsx";

export default function PersonFinderTab({ backendUrl }) {
  const [running, setRunning] = useState(false);
  const [targetSpotted, setTargetSpotted] = useState(false);
  const [targetInfo, setTargetInfo] = useState(null);
  const [logs, setLogs] = useState([]);
  const [maps, setMaps] = useState([]);
  const [selectedMap, setSelectedMap] = useState("my_new_map.yaml");

  // Search parameters
  const [spacing, setSpacing] = useState(0.5);
  const [minWallDist, setMinWallDist] = useState(0.3);
  const [spinAtStart, setSpinAtStart] = useState(true);
  const [startSpinDist, setStartSpinDist] = useState(3.14);
  const [spinCornersOnly, setSpinCornersOnly] = useState(true);
  const [returnHomeOnFinish, setReturnHomeOnFinish] = useState(true);
  const [returningHome, setReturningHome] = useState(false);
  const [actionLoading, setActionLoading] = useState(false);

  // Face enrollment state
  const [personName, setPersonName] = useState("");
  const [previewImage, setPreviewImage] = useState(null);
  const [enrolling, setEnrolling] = useState(false);
  const [enrollFeedback, setEnrollFeedback] = useState(null);
  const [facesList, setFacesList] = useState([]);
  const [showDepth, setShowDepth] = useState(false);
  const [streamTs, setStreamTs] = useState(Date.now());
  const fileInputRef = useRef(null);

  useEffect(() => {
    fetchFaces();
    fetchMaps();
    const interval = setInterval(async () => {
      try {
        const res = await fetch(`${backendUrl}/api/status`);
        if (res.ok) {
          const data = await res.json();
          setRunning(data.apps?.person_finder || false);
          setTargetSpotted(data.apps?.target_spotted || false);
          setTargetInfo(data.apps?.target_info || null);
        }
        const logRes = await fetch(`${backendUrl}/api/logs/person_finder`);
        if (logRes.ok) {
          const logData = await logRes.json();
          setLogs(logData.logs || []);
        }
      } catch (e) {}
    }, 1500);
    return () => clearInterval(interval);
  }, [backendUrl]);

  async function fetchFaces() {
    try {
      const res = await fetch(`${backendUrl}/api/faces`);
      if (res.ok) {
        const data = await res.json();
        setFacesList(data.faces || []);
      }
    } catch (e) {}
  }

  async function fetchMaps() {
    try {
      const res = await fetch(`${backendUrl}/api/maps`);
      if (res.ok) {
        const data = await res.json();
        const mapList = data.maps || [];
        setMaps(mapList);
        if (mapList.length > 0 && !mapList.some((m) => m.name === selectedMap)) {
          setSelectedMap(mapList[0].name);
        }
      }
    } catch (e) {}
  }

  async function handleStartMission() {
    setActionLoading(true);
    try {
      const res = await fetch(`${backendUrl}/api/app/person_finder/start`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          map: selectedMap,
          spacing: parseFloat(spacing),
          min_wall_dist: parseFloat(minWallDist),
          spin_at_start: spinAtStart,
          start_spin_dist: parseFloat(startSpinDist),
          spin_corners_only: spinCornersOnly,
          return_home: returnHomeOnFinish,
        }),
      });
      const data = await res.json();
      if (!res.ok) alert(data.message || "Failed to start person search");
      else setRunning(true);
    } catch (err) {
      alert("Error starting search: " + err.message);
    } finally {
      setActionLoading(false);
    }
  }

  async function handleStopMission() {
    setActionLoading(true);
    try {
      await fetch(`${backendUrl}/api/app/person_finder/stop`, { method: "POST" });
      setRunning(false);
    } catch (err) {
      alert("Error stopping search: " + err.message);
    } finally {
      setActionLoading(false);
    }
  }

  async function handleResetSearch() {
    setActionLoading(true);
    try {
      const res = await fetch(`${backendUrl}/api/app/person_finder/reset`, { method: "POST" });
      if (res.ok) {
        setTargetSpotted(false);
        setTargetInfo(null);
      }
    } catch (err) {
      console.error("Failed to reset search:", err);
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
        body: JSON.stringify({ source: "person_finder" }),
      });
      const data = await res.json();
      if (!res.ok) alert(data.message || "Failed to send return-home goal");
    } catch (err) {
      alert("Error returning home: " + err.message);
    } finally {
      setTimeout(() => setReturningHome(false), 1000);
    }
  }

  function handleFileChange(e) {
    const file = e.target.files[0];
    if (file) {
      const reader = new FileReader();
      reader.onload = () => setPreviewImage(reader.result);
      reader.readAsDataURL(file);
    }
  }

  async function handleTakeSnapshot() {
    try {
      const res = await fetch(`${backendUrl}/api/snapshot`);
      if (!res.ok) throw new Error("Camera frame unavailable");
      const blob = await res.blob();
      const reader = new FileReader();
      reader.onload = () => setPreviewImage(reader.result);
      reader.readAsDataURL(blob);
    } catch (err) {
      setEnrollFeedback({ type: "error", text: "Snapshot error: " + err.message });
    }
  }

  async function handleEnrollPerson(e) {
    e.preventDefault();
    if (!personName.trim()) {
      setEnrollFeedback({ type: "error", text: "Please enter the person's name." });
      return;
    }
    setEnrolling(true);
    setEnrollFeedback(null);
    try {
      const res = await fetch(`${backendUrl}/api/faces/enroll`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          name: personName.trim(),
          image: previewImage,
        }),
      });
      const data = await res.json();
      if (res.ok && data.success) {
        setEnrollFeedback({
          type: "success",
          text: `Successfully enrolled "${personName}" into reference_faces/!`,
        });
        setPersonName("");
        setPreviewImage(null);
        if (fileInputRef.current) fileInputRef.current.value = "";
        fetchFaces();
      } else {
        setEnrollFeedback({ type: "error", text: data.error || "Enrollment failed." });
      }
    } catch (err) {
      setEnrollFeedback({ type: "error", text: "Enrollment request error: " + err.message });
    } finally {
      setEnrolling(false);
      setTimeout(() => setEnrollFeedback(null), 5000);
    }
  }

  async function handleDeletePerson(personId, name) {
    if (!confirm(`Delete reference face for "${name}"?`)) return;
    try {
      const res = await fetch(`${backendUrl}/api/faces/delete`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ id: personId }),
      });
      if (res.ok) {
        fetchFaces();
      }
    } catch (e) {
      alert("Delete failed: " + e.message);
    }
  }

  return (
    <div className="flex flex-col gap-6">
      {/* Target Discovery Alert Banner */}
      {targetSpotted && (
        <section className="p-4 rounded-xl border border-emerald-500/50 bg-emerald-500/10 flex items-center justify-between gap-4 animate-pulse shadow-lg shadow-emerald-500/10">
          <div className="flex items-center gap-3">
            <div className="w-10 h-10 rounded-lg bg-emerald-500/20 text-emerald-400 flex items-center justify-center shrink-0">
              <CheckCircle2 className="w-6 h-6" />
            </div>
            <div>
              <h3 className="text-sm font-bold text-emerald-400 tracking-wide uppercase">
                Target Person Located on Map!
              </h3>
              <p className="text-xs text-slate-300 font-mono mt-0.5">
                {targetInfo || "Latched static transform: map -> target_<name>_final · 3D Marker Pinned"}
              </p>
            </div>
          </div>
          <div className="flex items-center gap-2">
            <button
              id="banner-reset-search-btn"
              onClick={handleResetSearch}
              disabled={actionLoading}
              className="flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-emerald-500/20 hover:bg-emerald-500/30 text-emerald-300 text-xs font-semibold border border-emerald-500/40 transition-colors shadow-sm"
              title="Reset target status & unlatch markers"
            >
              <RotateCcw className="w-3.5 h-3.5" />
              <span>Reset Search</span>
            </button>
            <button
              onClick={() => setTargetSpotted(false)}
              className="p-1.5 rounded-lg text-slate-400 hover:text-white hover:bg-slate-800/60 transition-colors"
              title="Dismiss banner"
            >
              <X className="w-4 h-4" />
            </button>
          </div>
        </section>
      )}

      {/* Autonomous Person Search Launcher Card */}
      <section className="card-minimal bg-dark-900/80 border-cyan-500/30">
        <div className="flex flex-col md:flex-row justify-between items-start md:items-center gap-4 pb-4 border-b border-slate-800">
          <div>
            <div className="flex items-center gap-2">
              <Target className="w-5 h-5 text-cyan-400" />
              <h2 className="text-base font-semibold text-white">Autonomous Person Finding &amp; Navigation</h2>
            </div>
            <p className="text-xs text-slate-400 mt-1">
              Nav2 static navigation + InsightFace RealSense 3D perception + Flood-Fill map coverage
            </p>
          </div>

          <div className="flex items-center gap-3">
            <span className={`pill-badge ${running ? "pill-online" : "pill-offline"}`}>
              <span className={`w-1.5 h-1.5 rounded-full ${running ? "bg-emerald-400 animate-pulse" : "bg-slate-500"}`} />
              <span>{running ? "Search Mission Active" : "Standby / Idle"}</span>
            </span>
          </div>
        </div>

        {/* Configuration Row */}
        <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-4 gap-4 pt-2">
          <div>
            <label htmlFor="select-map" className="text-xs text-slate-400 block mb-1">
              Select Static Map:
            </label>
            <select
              id="select-map"
              value={selectedMap}
              onChange={(e) => setSelectedMap(e.target.value)}
              disabled={running}
              className="input-minimal text-xs"
            >
              {maps.length === 0 ? (
                <option value="my_new_map.yaml">my_new_map.yaml (default)</option>
              ) : (
                maps.map((m) => (
                  <option key={m.name} value={m.name}>
                    {m.name}
                  </option>
                ))
              )}
            </select>
          </div>

          <div>
            <label htmlFor="spacing-input" className="text-xs text-slate-400 block mb-1">
              Grid Spacing (meters):
            </label>
            <input
              id="spacing-input"
              type="number"
              step="0.1"
              min="0.3"
              max="3.0"
              value={spacing}
              onChange={(e) => setSpacing(e.target.value)}
              disabled={running}
              className="input-minimal text-xs font-mono"
            />
          </div>

          <div>
            <label htmlFor="wall-dist-input" className="text-xs text-slate-400 block mb-1">
              Wall Clearance (meters):
            </label>
            <input
              id="wall-dist-input"
              type="number"
              step="0.05"
              min="0.2"
              max="1.0"
              value={minWallDist}
              onChange={(e) => setMinWallDist(e.target.value)}
              disabled={running}
              className="input-minimal text-xs font-mono"
            />
          </div>

          <div>
            <label htmlFor="start-spin-dist-input" className="text-xs text-slate-400 block mb-1">
              Startup Spin (radians):
            </label>
            <input
              id="start-spin-dist-input"
              type="number"
              step="0.5"
              min="1.0"
              max="6.28"
              value={startSpinDist}
              onChange={(e) => setStartSpinDist(e.target.value)}
              disabled={running || !spinAtStart}
              className="input-minimal text-xs font-mono"
            />
          </div>
        </div>

        {/* Checkbox Options */}
        <div className="flex flex-wrap gap-6 pt-1 text-xs text-slate-300">
          <label className="flex items-center gap-2 cursor-pointer select-none">
            <input
              type="checkbox"
              checked={spinAtStart}
              onChange={(e) => setSpinAtStart(e.target.checked)}
              disabled={running}
              className="rounded bg-dark-850 border-slate-700 text-cyan-500 focus:ring-0"
            />
            <span>Spin at Start Position (panoramic 360°/180° scan before navigating)</span>
          </label>

          <label className="flex items-center gap-2 cursor-pointer select-none">
            <input
              type="checkbox"
              checked={spinCornersOnly}
              onChange={(e) => setSpinCornersOnly(e.target.checked)}
              disabled={running}
              className="rounded bg-dark-850 border-slate-700 text-cyan-500 focus:ring-0"
            />
            <span>Spin at Corners Only (skip in-place rotations along straight corridors)</span>
          </label>

          <label className="flex items-center gap-2 cursor-pointer select-none">
            <input
              type="checkbox"
              checked={returnHomeOnFinish}
              onChange={(e) => setReturnHomeOnFinish(e.target.checked)}
              disabled={running}
              className="rounded bg-dark-850 border-slate-700 text-cyan-500 focus:ring-0"
            />
            <span>Return to Home automatically when finished / target found</span>
          </label>
        </div>

        {/* Action Buttons */}
        <div className="flex items-center gap-3 pt-2 flex-wrap">
          {!running ? (
            <button
              id="start-person-search-btn"
              onClick={handleStartMission}
              disabled={actionLoading}
              className="btn-primary"
            >
              <Play className="w-4 h-4" />
              <span>Launch Autonomous Person Search</span>
            </button>
          ) : (
            <button
              id="stop-person-search-btn"
              onClick={handleStopMission}
              disabled={actionLoading}
              className="btn-danger"
            >
              <Square className="w-4 h-4" />
              <span>Abort / Stop Person Search</span>
            </button>
          )}

          <button
            id="reset-person-search-btn"
            onClick={handleResetSearch}
            disabled={actionLoading}
            className="btn-secondary flex items-center gap-1.5"
            title="Reset target spotted state and unlatch markers"
          >
            <RotateCcw className="w-4 h-4 text-cyan-400" />
            <span>Reset Search State</span>
          </button>

          <button
            id="return-home-person-btn"
            onClick={handleReturnHome}
            disabled={!running || returningHome}
            className="btn-secondary flex items-center gap-1.5"
            title="Stop patrol waypoints and navigate back to starting home pose"
          >
            <Home className="w-4 h-4 text-cyan-400" />
            <span>{returningHome ? "Sending Home..." : "Return to Home"}</span>
          </button>
        </div>
      </section>

      {/* Collapsible Nav2 Footprint & Costmap Parameters */}
      <NavParamsCard backendUrl={backendUrl} isNavActive={running} />

      {/* Main Grid: Live Camera Stream & Reference Faces */}
      <div className="grid grid-cols-1 lg:grid-cols-12 gap-6">
        {/* Left Column: Perception Stream (7 cols) */}
        <article className="lg:col-span-7 card-minimal flex flex-col justify-between">
          <div className="flex items-center justify-between pb-3 border-b border-slate-800">
            <div>
              <h3 className="text-sm font-semibold text-slate-200">RealSense Deep Perception Stream</h3>
              <p className="text-xs text-slate-400">ArcFace Bounding Boxes · 3D Spatial Coordinates</p>
            </div>

            <div className="flex items-center gap-1.5">
              <button
                className={`text-xs px-2.5 py-1 rounded-md transition-colors ${
                  !showDepth ? "bg-cyan-500/20 text-cyan-300 font-medium" : "text-slate-400 hover:bg-slate-800"
                }`}
                onClick={() => setShowDepth(false)}
              >
                RGB Detection
              </button>
              <button
                className={`text-xs px-2.5 py-1 rounded-md transition-colors ${
                  showDepth ? "bg-cyan-500/20 text-cyan-300 font-medium" : "text-slate-400 hover:bg-slate-800"
                }`}
                onClick={() => setShowDepth(true)}
              >
                Depth Colormap
              </button>
              <button
                onClick={() => setStreamTs(Date.now())}
                className="p-1 rounded hover:bg-slate-800 text-slate-400 hover:text-white"
                title="Reload stream"
              >
                <RefreshCw className="w-3.5 h-3.5" />
              </button>
            </div>
          </div>

          <div className="my-3 bg-black/90 rounded-lg border border-slate-800/80 overflow-hidden flex items-center justify-center min-h-[380px] relative">
            <img
              src={`${backendUrl}/api/${showDepth ? "depth_stream" : "stream"}?t=${streamTs}`}
              alt="Live Perception Feed"
              className="w-full max-h-[460px] object-contain"
              onError={(e) => { e.target.style.display = "none"; }}
              onLoad={(e) => { e.target.style.display = "block"; }}
            />
          </div>

          <div className="pt-2 border-t border-slate-800/80 text-xs font-mono text-slate-400 flex justify-between items-center">
            <span>Intel RealSense D435i</span>
            <span className="text-slate-500">MJPEG Stream · 30 FPS</span>
          </div>
        </article>

        {/* Right Column: Face Enrollment & Gallery (5 cols) */}
        <div className="lg:col-span-5 flex flex-col gap-6">
          {/* Enrollment Card */}
          <article className="card-minimal">
            <div className="flex items-center justify-between pb-3 border-b border-slate-800">
              <div className="flex items-center gap-2">
                <UserPlus className="w-4 h-4 text-cyan-400" />
                <h3 className="text-sm font-semibold text-slate-200">Enroll Target Face</h3>
              </div>
              <span className="pill-badge bg-emerald-500/10 text-emerald-400 border-emerald-500/30">
                buffalo_l
              </span>
            </div>

            <form onSubmit={handleEnrollPerson} className="pt-3 flex flex-col gap-3">
              <div>
                <label htmlFor="person-name-field" className="text-xs text-slate-400 block mb-1">
                  Person Name:
                </label>
                <input
                  id="person-name-field"
                  type="text"
                  placeholder="e.g. Amrit or Devanshu"
                  value={personName}
                  onChange={(e) => setPersonName(e.target.value)}
                  disabled={enrolling}
                  className="input-minimal text-xs"
                />
              </div>

              <div>
                <label className="text-xs text-slate-400 block mb-1">Photo Source:</label>
                <div className="flex gap-2">
                  <button
                    type="button"
                    onClick={() => fileInputRef.current && fileInputRef.current.click()}
                    disabled={enrolling}
                    className="btn-secondary text-xs flex-1"
                  >
                    <Upload className="w-3.5 h-3.5" />
                    <span>Upload File</span>
                  </button>

                  <button
                    type="button"
                    onClick={handleTakeSnapshot}
                    disabled={enrolling}
                    className="btn-secondary text-xs flex-1"
                  >
                    <Camera className="w-3.5 h-3.5" />
                    <span>Camera Snapshot</span>
                  </button>

                  <input
                    ref={fileInputRef}
                    type="file"
                    accept="image/*"
                    style={{ display: "none" }}
                    onChange={handleFileChange}
                  />
                </div>
              </div>

              {previewImage && (
                <div className="relative inline-block mt-1">
                  <img
                    src={previewImage}
                    alt="Preview"
                    className="w-20 h-20 rounded-lg object-cover border-2 border-cyan-400 shadow-sm"
                  />
                  <button
                    type="button"
                    onClick={() => setPreviewImage(null)}
                    className="absolute -top-2 -right-2 bg-rose-600 hover:bg-rose-500 text-white rounded-full p-1"
                    title="Remove preview"
                  >
                    <X className="w-3 h-3" />
                  </button>
                </div>
              )}

              <button
                id="enroll-person-btn"
                type="submit"
                disabled={enrolling || !personName.trim()}
                className="btn-success text-xs py-2.5 mt-1"
              >
                <UserPlus className="w-4 h-4" />
                <span>{enrolling ? "Enrolling & Extracting Embedding..." : "Enroll Reference Face"}</span>
              </button>

              {enrollFeedback && (
                <div
                  className={`p-2.5 rounded-lg text-xs font-medium border ${
                    enrollFeedback.type === "success"
                      ? "bg-emerald-500/10 border-emerald-500/30 text-emerald-300"
                      : "bg-rose-500/10 border-rose-500/30 text-rose-300"
                  }`}
                >
                  {enrollFeedback.text}
                </div>
              )}
            </form>
          </article>

          {/* Enrolled Reference Gallery */}
          <article className="card-minimal flex-1">
            <div className="flex items-center justify-between pb-3 border-b border-slate-800">
              <h3 className="text-sm font-semibold text-slate-200">Enrolled Reference Gallery</h3>
              <span className="text-xs text-slate-400 font-mono">{facesList.length} Faces</span>
            </div>

            <div className="mt-3 max-h-56 overflow-y-auto space-y-2 pr-1">
              {facesList.length === 0 ? (
                <div className="text-xs text-slate-500 text-center py-6">
                  No reference faces enrolled yet. Use form above to add target persons.
                </div>
              ) : (
                facesList.map((face) => (
                  <div
                    key={face.id}
                    className="flex items-center justify-between p-2.5 rounded-lg bg-dark-950/60 border border-slate-800/80 gap-3"
                  >
                    <img
                      src={`${backendUrl}/reference_faces/${face.image_file}`}
                      alt={face.name}
                      className="w-10 h-10 rounded-lg object-cover border border-slate-700 bg-slate-900"
                      onError={(e) => {
                        e.target.src = "data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' width='40' height='40'%3E%3Crect width='40' height='40' fill='%231e293b'/%3E%3C/svg%3E";
                      }}
                    />
                    <div className="flex-1 min-w-0">
                      <div className="text-xs font-semibold text-white truncate">{face.name}</div>
                      <div className="text-[10px] text-slate-400">{face.created_at}</div>
                    </div>
                    <button
                      onClick={() => handleDeletePerson(face.id, face.name)}
                      className="p-1.5 rounded hover:bg-rose-500/20 text-slate-400 hover:text-rose-400 transition-colors"
                      title="Delete reference face"
                    >
                      <Trash2 className="w-3.5 h-3.5" />
                    </button>
                  </div>
                ))
              )}
            </div>
          </article>
        </div>
      </div>

      {/* Live Mission Terminal Logs */}
      <article className="card-minimal">
        <div className="flex items-center justify-between pb-3 border-b border-slate-800">
          <div className="flex items-center gap-2">
            <Terminal className="w-4 h-4 text-cyan-400" />
            <h3 className="text-sm font-semibold text-slate-200">
              Person Finder &amp; Navigator Live Mission Logs
            </h3>
          </div>
          <span className="pill-badge bg-slate-800 text-slate-400 border-slate-700">
            person_finder_node + map_search_navigator
          </span>
        </div>

        <div className="mt-3 bg-black/90 border border-slate-800/90 rounded-lg p-3 font-mono text-xs text-cyan-300/90 h-44 overflow-y-auto flex flex-col-reverse space-y-reverse space-y-1">
          {logs.length === 0 ? (
            <div className="text-slate-500 text-center my-auto">
              Mission logs will stream here when search is initiated.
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
