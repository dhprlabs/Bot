import React, { useEffect, useRef, useState, useCallback } from "react";
import * as ROSLIB from "roslib";
import ExplorationTab from "./components/ExplorationTab.jsx";
import PersonFinderTab from "./components/PersonFinderTab.jsx";
import TeleopTab from "./components/TeleopTab.jsx";
import MotionTestTab from "./components/MotionTestTab.jsx";
import "./App.css";

const DEFAULT_BACKEND_PORT = 5001;
const DEFAULT_ROS_PORT = 9090;

export default function App() {
  const [activeTab, setActiveTab] = useState("exploration"); // 'exploration' | 'person_finder' | 'teleop' | 'motion_test'

  // Host configuration
  const hostname = window.location.hostname || "localhost";
  const [backendUrl, setBackendUrl] = useState(`http://${hostname}:${DEFAULT_BACKEND_PORT}`);
  const [rosUrl, setRosUrl] = useState(`ws://${hostname}:${DEFAULT_ROS_PORT}`);

  // Connection states
  const [backendConnected, setBackendConnected] = useState(false);
  const [rosConnected, setRosConnected] = useState(false);
  const [showConfig, setShowConfig] = useState(false);

  // ROS 2 State
  const [odom, setOdom] = useState({ x: 0, y: 0, yaw: 0, linear: 0, angular: 0 });
  const [mapMeta, setMapMeta] = useState(null);
  const rosRef = useRef(null);
  const topicsRef = useRef([]);
  const mapCanvasRef = useRef(null);

  // ── 1. Backend Health Check ──
  useEffect(() => {
    let timer = null;
    async function checkBackend() {
      try {
        const res = await fetch(`${backendUrl}/api/status?t=${Date.now()}`);
        if (res.ok) {
          const data = await res.json();
          setBackendConnected(true);
          // If backend has odom, use it if ROSLIB is disconnected
          if (!rosRef.current?.isConnected && data.odom) {
            setOdom(data.odom);
          }
        } else {
          setBackendConnected(false);
        }
      } catch (e) {
        setBackendConnected(false);
      }
      timer = setTimeout(checkBackend, 2000);
    }
    checkBackend();
    return () => clearTimeout(timer);
  }, [backendUrl]);

  // ── 2. ROS 2 WebSocket (rosbridge) Connection ──
  const disconnectRos = useCallback(() => {
    topicsRef.current.forEach((t) => {
      try { t.unsubscribe(); } catch (e) {}
    });
    topicsRef.current = [];
    if (rosRef.current) {
      try { rosRef.current.close(); } catch (e) {}
      rosRef.current = null;
    }
    setRosConnected(false);
  }, []);

  const connectRos = useCallback(() => {
    disconnectRos();
    try {
      const ros = new ROSLIB.Ros({ url: rosUrl.trim() });
      rosRef.current = ros;

      ros.on("connection", () => setRosConnected(true));
      ros.on("error", () => setRosConnected(false));
      ros.on("close", () => setRosConnected(false));

      const subscribe = (name, messageType, callback) => {
        const topic = new ROSLIB.Topic({ ros, name, messageType, queue_length: 1 });
        topic.subscribe(callback);
        topicsRef.current.push(topic);
        return topic;
      };

      // Map subscription
      subscribe("/map", "nav_msgs/OccupancyGrid", (msg) => {
        setMapMeta({
          width: msg.info.width,
          height: msg.info.height,
          resolution: msg.info.resolution,
          frame: msg.header.frame_id || "map",
        });
        drawMap(msg);
      });

      // Odometry subscription
      subscribe("/odom", "nav_msgs/Odometry", (msg) => {
        const p = msg.pose.pose.position;
        const q = msg.pose.pose.orientation;
        const yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
        setOdom({
          x: p.x,
          y: p.y,
          yaw: (yaw * 180) / Math.PI,
          linear: msg.twist.twist.linear.x,
          angular: msg.twist.twist.angular.z,
        });
      });
    } catch (err) {
      setRosConnected(false);
    }
  }, [rosUrl, disconnectRos]);

  // Draw occupancy grid canvas
  function drawMap(msg) {
    const canvas = mapCanvasRef.current;
    if (!canvas) return;
    const width = msg.info.width;
    const height = msg.info.height;
    if (!width || !height || msg.data.length !== width * height) return;

    canvas.width = width;
    canvas.height = height;
    const ctx = canvas.getContext("2d");
    const pixels = ctx.createImageData(width, height);

    for (let i = 0; i < msg.data.length; i++) {
      const value = msg.data[i];
      // -1: unknown (gray), 0: free (white), 100: lethal obstacle (dark)
      let shade = 120;
      if (value === 0) shade = 255;
      else if (value > 0) shade = Math.max(0, Math.round(255 - value * 2.5));

      const j = i * 4;
      pixels.data[j] = shade;
      pixels.data[j + 1] = shade;
      pixels.data[j + 2] = shade;
      pixels.data[j + 3] = 255;
    }

    // Flip vertically because occupancy grid origin is bottom-left
    const rowBytes = width * 4;
    const temp = new Uint8ClampedArray(rowBytes);
    for (let y = 0; y < Math.floor(height / 2); y++) {
      const top = y * rowBytes;
      const bottom = (height - 1 - y) * rowBytes;
      temp.set(pixels.data.subarray(top, top + rowBytes));
      pixels.data.copyWithin(top, bottom, bottom + rowBytes);
      pixels.data.set(temp, bottom);
    }
    ctx.putImageData(pixels, 0, 0);
  }

  // Publish velocity through rosbridge if available, else fallback to backend REST
  const publishCmdVel = useCallback((vx, vy, wz) => {
    if (rosRef.current && rosConnected) {
      const cmd = new ROSLIB.Topic({
        ros: rosRef.current,
        name: "/cmd_vel",
        messageType: "geometry_msgs/Twist",
      });
      cmd.publish({
        linear: { x: vx, y: vy, z: 0 },
        angular: { x: 0, y: 0, z: wz },
      });
    } else {
      fetch(`${backendUrl}/api/teleop/cmd_vel`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ linear_x: vx, linear_y: vy, angular_z: wz }),
      }).catch(() => {});
    }
  }, [backendUrl, rosConnected]);

  // Connect ROS on mount
  useEffect(() => {
    connectRos();
    return () => disconnectRos();
  }, [connectRos, disconnectRos]);

  return (
    <div className="app-shell">
      {/* Top Header */}
      <header className="header">
        <div className="brand">
          <div className="eyebrow">AUTONOMOUS MOBILE ROBOT · JETSON ORIN NANO</div>
          <h1>AGV Mission Control &amp; Perception Dashboard</h1>
          <p className="subheading">
            Autonomous Frontier SLAM · InsightFace ArcFace Person Search · Holonomic Mecanum Teleop
          </p>
        </div>

        <div className="header-status-group">
          <div className={`status-pill ${backendConnected ? "online" : "offline"}`}>
            <span className="dot" />
            <span>API: {backendConnected ? "ONLINE (5001)" : "OFFLINE"}</span>
          </div>
          <div className={`status-pill ${rosConnected ? "online" : "offline"}`}>
            <span className="dot" />
            <span>ROS 2: {rosConnected ? "CONNECTED" : "DISCONNECTED"}</span>
          </div>
          <button
            id="toggle-config-btn"
            className="btn-icon"
            onClick={() => setShowConfig(!showConfig)}
            title="Configure connection URLs"
          >
            ⚙️
          </button>
        </div>
      </header>

      {/* Collapsible Connection Settings Bar */}
      {showConfig && (
        <div className="connection-bar panel">
          <div className="bar-item">
            <label htmlFor="backend-url-input">Backend URL:</label>
            <input
              id="backend-url-input"
              value={backendUrl}
              onChange={(e) => setBackendUrl(e.target.value)}
              placeholder="http://localhost:5001"
            />
          </div>
          <div className="bar-item">
            <label htmlFor="ros-url-input">ROS 2 WebSocket URL:</label>
            <input
              id="ros-url-input"
              value={rosUrl}
              onChange={(e) => setRosUrl(e.target.value)}
              placeholder="ws://localhost:9090"
            />
          </div>
          <button className="btn btn-sm btn-primary" onClick={connectRos}>Reconnect ROS</button>
          <button className="btn btn-sm btn-secondary" onClick={() => setShowConfig(false)}>Hide</button>
        </div>
      )}

      {/* Navigation Tabs */}
      <nav className="tab-navigation">
        <button
          id="tab-exploration"
          className={`tab-btn ${activeTab === "exploration" ? "active" : ""}`}
          onClick={() => setActiveTab("exploration")}
        >
          <span className="tab-icon">🗺️</span>
          <span>1. Autonomous Exploration &amp; SLAM</span>
        </button>

        <button
          id="tab-person-finder"
          className={`tab-btn ${activeTab === "person_finder" ? "active" : ""}`}
          onClick={() => setActiveTab("person_finder")}
        >
          <span className="tab-icon">🎯</span>
          <span>2. Person Finder &amp; Faces</span>
        </button>

        <button
          id="tab-teleop"
          className={`tab-btn ${activeTab === "teleop" ? "active" : ""}`}
          onClick={() => setActiveTab("teleop")}
        >
          <span className="tab-icon">🎮</span>
          <span>3. Mecanum Teleop Override</span>
        </button>

        <button
          id="tab-motion-test"
          className={`tab-btn ${activeTab === "motion_test" ? "active" : ""}`}
          onClick={() => setActiveTab("motion_test")}
        >
          <span className="tab-icon">🧪</span>
          <span>4. Motion Calibration Test</span>
        </button>
      </nav>

      {/* Main Tab Views */}
      <main className="tab-content-area">
        {activeTab === "exploration" && (
          <ExplorationTab
            backendUrl={backendUrl}
            rosConnected={rosConnected}
            odom={odom}
            mapMeta={mapMeta}
            mapCanvasRef={mapCanvasRef}
          />
        )}

        {activeTab === "person_finder" && (
          <PersonFinderTab backendUrl={backendUrl} />
        )}

        {activeTab === "teleop" && (
          <TeleopTab
            backendUrl={backendUrl}
            odom={odom}
            publishCmdVel={publishCmdVel}
          />
        )}

        {activeTab === "motion_test" && (
          <MotionTestTab backendUrl={backendUrl} />
        )}
      </main>

      <footer className="footer">
        Autonomous Ground Vehicle Dashboard · ROS 2 Humble · Jetson Orin Nano · Intel RealSense D435i
      </footer>
    </div>
  );
}
