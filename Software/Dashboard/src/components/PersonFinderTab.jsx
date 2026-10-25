import React, { useState, useEffect, useRef } from "react";

export default function PersonFinderTab({ backendUrl }) {
  // App mission state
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

  // Poll status & faces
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
          text: `Successfully enrolled "${personName}" into Segmentation_Model/reference_faces/!`,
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
    <div className="tab-pane">
      {/* Target Discovery Alert Banner */}
      {targetSpotted && (
        <section className="target-spotted-banner">
          <div className="banner-icon">🎯</div>
          <div className="banner-text">
            <h3>TARGET PERSON DETECTED ON MAP!</h3>
            <p>{targetInfo || "Permanent static transform latched: map -> target_<name>_final"}</p>
          </div>
          <button className="btn btn-secondary" onClick={() => setTargetSpotted(false)}>Dismiss Banner</button>
        </section>
      )}

      {/* Autonomous Person Search Launcher */}
      <section className="panel highlight-panel">
        <div className="panel-header">
          <div>
            <h2>Autonomous Person Finding &amp; Navigation</h2>
            <p className="subtext">
              Nav2 static navigation + InsightFace RealSense 3D perception + Flood-Fill map search navigator
            </p>
          </div>
          <div className={`status-badge ${running ? "active" : "idle"}`}>
            <span className="dot" />
            {running ? "SEARCH MISSION RUNNING" : "IDLE"}
          </div>
        </div>

        {/* Configuration Row */}
        <div className="search-config-grid">
          <div className="config-item">
            <label htmlFor="select-map">Select Map:</label>
            <select
              id="select-map"
              value={selectedMap}
              onChange={(e) => setSelectedMap(e.target.value)}
              disabled={running}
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

          <div className="config-item">
            <label htmlFor="spacing-input">Grid Spacing (m):</label>
            <input
              id="spacing-input"
              type="number"
              step="0.1"
              min="0.3"
              max="3.0"
              value={spacing}
              onChange={(e) => setSpacing(e.target.value)}
              disabled={running}
            />
          </div>

          <div className="config-item">
            <label htmlFor="wall-dist-input">Wall Clearance (m):</label>
            <input
              id="wall-dist-input"
              type="number"
              step="0.05"
              min="0.2"
              max="1.0"
              value={minWallDist}
              onChange={(e) => setMinWallDist(e.target.value)}
              disabled={running}
            />
          </div>

          <div className="config-item">
            <label htmlFor="start-spin-dist-input">Start Spin Angle (rad):</label>
            <input
              id="start-spin-dist-input"
              type="number"
              step="0.5"
              min="1.0"
              max="6.28"
              value={startSpinDist}
              onChange={(e) => setStartSpinDist(e.target.value)}
              disabled={running || !spinAtStart}
            />
          </div>
        </div>

        <div className="checkbox-row">
          <label>
            <input
              type="checkbox"
              checked={spinAtStart}
              onChange={(e) => setSpinAtStart(e.target.checked)}
              disabled={running}
            />
            Spin at Start Position (360°/180° scan before navigating)
          </label>

          <label>
            <input
              type="checkbox"
              checked={spinCornersOnly}
              onChange={(e) => setSpinCornersOnly(e.target.checked)}
              disabled={running}
            />
            Spin at Corners Only (skip straight corridors for faster search)
          </label>
        </div>

        <div className="action-button-row">
          {!running ? (
            <button
              id="start-person-search-btn"
              className="btn btn-primary btn-large"
              onClick={handleStartMission}
              disabled={actionLoading}
            >
              🚀 Launch Autonomous Person Search
            </button>
          ) : (
            <button
              id="stop-person-search-btn"
              className="btn btn-danger btn-large"
              onClick={handleStopMission}
              disabled={actionLoading}
            >
              ⏹️ Abort / Stop Person Search
            </button>
          )}
        </div>
      </section>

      {/* Grid: Live Camera Stream & Reference Faces */}
      <div className="split-grid">
        {/* Left: Real-Time Perception Stream */}
        <article className="panel">
          <div className="panel-title">
            <div>
              <h3>RealSense Deep Perception Stream</h3>
              <p className="subtext">ArcFace Bounding Boxes · Similarity Scores · 3D XYZ Coordinates</p>
            </div>
            <div className="btn-group">
              <button
                className={`btn btn-sm ${!showDepth ? "active" : ""}`}
                onClick={() => setShowDepth(false)}
              >
                RGB Detection
              </button>
              <button
                className={`btn btn-sm ${showDepth ? "active" : ""}`}
                onClick={() => setShowDepth(true)}
              >
                Aligned Depth
              </button>
              <button
                className="btn btn-sm"
                onClick={() => setStreamTs(Date.now())}
                title="Reload stream"
              >
                🔄
              </button>
            </div>
          </div>

          <div className="video-container">
            <img
              src={`${backendUrl}/api/${showDepth ? "depth_stream" : "stream"}?t=${streamTs}`}
              alt="Perception Feed"
              className="stream-img"
              onError={(e) => {
                e.target.style.display = "none";
              }}
              onLoad={(e) => {
                e.target.style.display = "block";
              }}
            />
          </div>
        </article>

        {/* Right: Face Management */}
        <div className="side-column">
          <article className="panel">
            <div className="panel-title">
              <h3>Enroll Target Reference Face</h3>
              <span className="pill green">InsightFace</span>
            </div>

            <form onSubmit={handleEnrollPerson} className="enroll-form">
              <div className="form-group">
                <label htmlFor="person-name-field">Person Name:</label>
                <input
                  id="person-name-field"
                  type="text"
                  placeholder="e.g. Amrit or Devanshu"
                  value={personName}
                  onChange={(e) => setPersonName(e.target.value)}
                  disabled={enrolling}
                />
              </div>

              <div className="form-group">
                <label>Photo Source:</label>
                <div className="button-row">
                  <button
                    type="button"
                    className="btn btn-secondary btn-sm"
                    onClick={() => fileInputRef.current && fileInputRef.current.click()}
                    disabled={enrolling}
                  >
                    📁 Browse Photo
                  </button>
                  <button
                    type="button"
                    className="btn btn-secondary btn-sm"
                    onClick={handleTakeSnapshot}
                    disabled={enrolling}
                  >
                    📷 Camera Snapshot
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
                <div className="preview-container">
                  <img src={previewImage} alt="Preview" className="preview-thumbnail" />
                  <button
                    type="button"
                    className="btn-remove-preview"
                    onClick={() => setPreviewImage(null)}
                  >
                    ✖
                  </button>
                </div>
              )}

              <button
                id="enroll-person-btn"
                type="submit"
                className="btn btn-success btn-block"
                disabled={enrolling || !personName.trim()}
              >
                {enrolling ? "Enrolling & Extracting Embeddings..." : "💾 Save & Enroll Face"}
              </button>

              {enrollFeedback && (
                <div className={`feedback-alert ${enrollFeedback.type}`}>
                  {enrollFeedback.text}
                </div>
              )}
            </form>
          </article>

          {/* Enrolled Gallery */}
          <article className="panel">
            <div className="panel-title">
              <h3>Enrolled Reference Faces</h3>
              <span className="pill">{facesList.length} Faces</span>
            </div>

            <div className="faces-gallery">
              {facesList.length === 0 ? (
                <div className="empty-state">No reference faces registered. Add one above!</div>
              ) : (
                facesList.map((face) => (
                  <div key={face.id} className="face-card">
                    <img
                      src={`${backendUrl}/reference_faces/${face.image_file}`}
                      alt={face.name}
                      className="face-avatar"
                      onError={(e) => {
                        e.target.src = "data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' width='48' height='48'%3E%3Crect width='48' height='48' fill='%23333'/%3E%3Ctext x='50%25' y='50%25' dominant-baseline='middle' text-anchor='middle' fill='%23aaa' font-size='14'%3EFace%3C/text%3E%3C/svg%3E";
                      }}
                    />
                    <div className="face-details">
                      <strong>{face.name}</strong>
                      <span className="face-date">{face.created_at}</span>
                    </div>
                    <button
                      className="btn-delete"
                      onClick={() => handleDeletePerson(face.id, face.name)}
                      title="Delete reference face"
                    >
                      🗑️
                    </button>
                  </div>
                ))
              )}
            </div>
          </article>
        </div>
      </div>

      {/* Search Mission Process Logs */}
      <article className="panel console-panel">
        <div className="panel-title">
          <h3>Person Finder &amp; Navigator Live Mission Logs</h3>
          <span className="pill">person_finder_node + map_search_navigator</span>
        </div>
        <div className="terminal-box" id="person-finder-logs">
          {logs.length === 0 ? (
            <div className="term-empty">Logs will appear here once the mission is launched.</div>
          ) : (
            logs.map((line, idx) => <div key={idx} className="log-line">{line}</div>)
          )}
        </div>
      </article>
    </div>
  );
}
