import React, { useEffect, useRef, useState, useCallback } from "react";
import * as ROSLIB from "roslib";
import {
  Map,
  Target,
  Gamepad2,
  Gauge,
  Wifi,
  WifiOff,
  Settings2,
  Cpu,
  Activity,
  Layers,
  Play,
  Square,
  RefreshCw,
} from "lucide-react";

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
  const [bringupRunning, setBringupRunning] = useState(false);
  const [bringupLoading, setBringupLoading] = useState(false);
  const [showConfig, setShowConfig] = useState(false);

  // ROS 2 Telemetry & Map
  const [odom, setOdom] = useState({ x: 0, y: 0, yaw: 0, linear: 0, angular: 0 });
  const [mapMeta, setMapMeta] = useState(null);
  const rosRef = useRef(null);
  const topicsRef = useRef([]);
  const mapCanvasRef = useRef(null);

  // Backend Health Poll
  useEffect(() => {
    let timer = null;
    async function checkBackend() {
      try {
        const res = await fetch(`${backendUrl}/api/status?t=${Date.now()}`);
        if (res.ok) {
          const data = await res.json();
          setBackendConnected(true);
          setBringupRunning(Boolean(data.apps?.bringup));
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

  const toggleBringup = async () => {
    setBringupLoading(true);
    try {
      const endpoint = bringupRunning ? "/api/app/bringup/stop" : "/api/app/bringup/start";
      await fetch(`${backendUrl}${endpoint}`, { method: "POST" });
      if (!bringupRunning) {
        // Attempt connecting to rosbridge after brief delay
        setTimeout(() => connectRos(), 3000);
      }
    } catch (e) {
      console.error("Bringup toggle error:", e);
    } finally {
      setTimeout(() => setBringupLoading(false), 1200);
    }
  };

  // ROS 2 WebSocket (rosbridge)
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

      subscribe("/map", "nav_msgs/OccupancyGrid", (msg) => {
        setMapMeta({
          width: msg.info.width,
          height: msg.info.height,
          resolution: msg.info.resolution,
          frame: msg.header.frame_id || "map",
        });
        drawMap(msg);
      });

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
      let shade = 100;
      if (value === 0) shade = 255;
      else if (value > 0) shade = Math.max(0, Math.round(255 - value * 2.5));

      const j = i * 4;
      pixels.data[j] = shade;
      pixels.data[j + 1] = shade;
      pixels.data[j + 2] = shade;
      pixels.data[j + 3] = 255;
    }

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

  useEffect(() => {
    connectRos();
    return () => disconnectRos();
  }, [connectRos, disconnectRos]);

  return (
    <div className="max-w-7xl mx-auto px-4 sm:px-6 lg:px-8 py-5 flex flex-col gap-6">
      {/* Minimalist Top Header */}
      <header className="flex flex-col sm:flex-row justify-between items-start sm:items-center gap-4 pb-4 border-b border-slate-800/80">
        <div className="flex items-center gap-3">
          <div className="w-10 h-10 rounded-xl bg-cyan-500/10 border border-cyan-500/30 flex items-center justify-center text-cyan-400">
            <Cpu className="w-5 h-5" />
          </div>
          <div>
            <div className="flex items-center gap-2">
              <span className="text-[10px] font-bold tracking-widest text-cyan-400 uppercase">
                Jetson Orin Nano
              </span>
              <span className="text-slate-600">/</span>
              <span className="text-[10px] font-medium text-slate-400 tracking-wider uppercase">
                ROS 2 Humble
              </span>
            </div>
            <h1 className="text-xl font-bold tracking-tight text-white">
              AGV Mission &amp; Perception Hub
            </h1>
          </div>
        </div>

        {/* Connectivity Status Indicators */}
        <div className="flex items-center gap-2.5 flex-wrap">
          <div className={`pill-badge ${backendConnected ? "pill-online" : "pill-offline"}`}>
            <span className={`w-1.5 h-1.5 rounded-full ${backendConnected ? "bg-emerald-400 animate-pulse" : "bg-slate-500"}`} />
            <span>API {backendConnected ? "Online" : "Offline"}</span>
          </div>

          <div className={`pill-badge ${rosConnected ? "pill-online" : "pill-offline"}`}>
            <span className={`w-1.5 h-1.5 rounded-full ${rosConnected ? "bg-emerald-400" : "bg-slate-500"}`} />
            <span>ROS {rosConnected ? "Connected" : "Disconnected"}</span>
          </div>

          {/* Hardware Bringup Launcher Button */}
          <button
            id="bringup-toggle-btn"
            onClick={toggleBringup}
            disabled={!backendConnected || bringupLoading}
            className={`flex items-center gap-1.5 px-3 py-1 rounded-lg text-xs font-semibold tracking-wide transition-all ${
              bringupRunning
                ? "bg-rose-500/10 hover:bg-rose-500/20 text-rose-300 border border-rose-500/30"
                : "bg-emerald-500/15 hover:bg-emerald-500/25 text-emerald-300 border border-emerald-500/40 shadow-sm shadow-emerald-950"
            } disabled:opacity-50 disabled:cursor-not-allowed`}
            title={bringupRunning ? "Stop Hardware Bringup & ROS Bridge" : "Start Motors, IMU, LiDAR & ROS Bridge"}
          >
            {bringupLoading ? (
              <RefreshCw className="w-3.5 h-3.5 animate-spin text-cyan-400" />
            ) : bringupRunning ? (
              <Square className="w-3 h-3 fill-rose-400 text-rose-400" />
            ) : (
              <Play className="w-3 h-3 fill-emerald-400 text-emerald-400" />
            )}
            <span>{bringupRunning ? "Stop Bringup" : "Start Bringup"}</span>
          </button>

          <button
            id="toggle-config-btn"
            onClick={() => setShowConfig(!showConfig)}
            className="p-1.5 rounded-lg bg-slate-800/60 hover:bg-slate-800 text-slate-300 hover:text-white border border-slate-700/60 transition-colors"
            title="Configure connection endpoints"
          >
            <Settings2 className="w-4 h-4" />
          </button>
        </div>
      </header>

      {/* Collapsible Connection Settings */}
      {showConfig && (
        <div className="card-minimal flex flex-wrap items-center gap-4 py-3 bg-dark-900/90 border-cyan-500/30 animate-fadeIn">
          <div className="flex items-center gap-2 flex-1 min-w-[240px]">
            <label htmlFor="backend-url-input" className="text-xs text-slate-400 font-medium whitespace-nowrap">
              Backend Endpoint:
            </label>
            <input
              id="backend-url-input"
              value={backendUrl}
              onChange={(e) => setBackendUrl(e.target.value)}
              placeholder="http://localhost:5001"
              className="input-minimal font-mono text-xs py-1.5"
            />
          </div>

          <div className="flex items-center gap-2 flex-1 min-w-[240px]">
            <label htmlFor="ros-url-input" className="text-xs text-slate-400 font-medium whitespace-nowrap">
              ROS 2 Bridge:
            </label>
            <input
              id="ros-url-input"
              value={rosUrl}
              onChange={(e) => setRosUrl(e.target.value)}
              placeholder="ws://localhost:9090"
              className="input-minimal font-mono text-xs py-1.5"
            />
          </div>

          <div className="flex items-center gap-2">
            <button onClick={connectRos} className="btn-secondary text-xs py-1.5 px-3">
              Reconnect ROS
            </button>
            <button onClick={() => setShowConfig(false)} className="btn-ghost text-xs py-1.5 px-2">
              Hide
            </button>
          </div>
        </div>
      )}

      {/* Minimalist Navigation Bar */}
      <nav className="flex items-center gap-1.5 p-1 bg-dark-900/90 border border-slate-800/80 rounded-xl overflow-x-auto">
        <button
          id="tab-exploration"
          onClick={() => setActiveTab("exploration")}
          className={`flex items-center gap-2.5 px-4 py-2 rounded-lg text-sm font-medium transition-all whitespace-nowrap ${
            activeTab === "exploration"
              ? "bg-slate-800 text-cyan-400 border border-slate-700/80 shadow-sm"
              : "text-slate-400 hover:text-slate-200 hover:bg-slate-800/40"
          }`}
        >
          <Map className="w-4 h-4" />
          <span>1. SLAM &amp; Exploration</span>
        </button>

        <button
          id="tab-person-finder"
          onClick={() => setActiveTab("person_finder")}
          className={`flex items-center gap-2.5 px-4 py-2 rounded-lg text-sm font-medium transition-all whitespace-nowrap ${
            activeTab === "person_finder"
              ? "bg-slate-800 text-cyan-400 border border-slate-700/80 shadow-sm"
              : "text-slate-400 hover:text-slate-200 hover:bg-slate-800/40"
          }`}
        >
          <Target className="w-4 h-4" />
          <span>2. Person Finder &amp; Faces</span>
        </button>

        <button
          id="tab-teleop"
          onClick={() => setActiveTab("teleop")}
          className={`flex items-center gap-2.5 px-4 py-2 rounded-lg text-sm font-medium transition-all whitespace-nowrap ${
            activeTab === "teleop"
              ? "bg-slate-800 text-cyan-400 border border-slate-700/80 shadow-sm"
              : "text-slate-400 hover:text-slate-200 hover:bg-slate-800/40"
          }`}
        >
          <Gamepad2 className="w-4 h-4" />
          <span>3. Mecanum Teleop</span>
        </button>

        <button
          id="tab-motion-test"
          onClick={() => setActiveTab("motion_test")}
          className={`flex items-center gap-2.5 px-4 py-2 rounded-lg text-sm font-medium transition-all whitespace-nowrap ${
            activeTab === "motion_test"
              ? "bg-slate-800 text-cyan-400 border border-slate-700/80 shadow-sm"
              : "text-slate-400 hover:text-slate-200 hover:bg-slate-800/40"
          }`}
        >
          <Gauge className="w-4 h-4" />
          <span>4. Motion Calibration</span>
        </button>
      </nav>

      {/* Active Tab View */}
      <main className="w-full">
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

      <footer className="pt-6 pb-2 border-t border-slate-900 text-center text-xs text-slate-500">
        AGV Dashboard · Jetson Orin Nano · ROS 2 Humble · Intel RealSense D435i · RPLidar C1
      </footer>
    </div>
  );
}
