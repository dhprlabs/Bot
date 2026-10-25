import React, { useState, useEffect, useCallback } from "react";
import {
  ArrowUp,
  ArrowDown,
  ArrowLeft,
  ArrowRight,
  ArrowUpLeft,
  ArrowUpRight,
  ArrowDownLeft,
  ArrowDownRight,
  RotateCcw,
  RotateCw,
  Octagon,
  SlidersHorizontal,
  Keyboard,
  Activity,
  ShieldAlert,
} from "lucide-react";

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

  // Keyboard navigation
  useEffect(() => {
    if (!keyboardActive) return;

    function handleKeyDown(e) {
      if (["INPUT", "TEXTAREA"].includes(e.target.tagName)) return;
      const key = e.key.toLowerCase();

      if (key === "w") {
        sendVel(linearSpeed, 0, 0);
        e.preventDefault();
      } else if (key === "s") {
        sendVel(-linearSpeed, 0, 0);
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
    <div className="flex flex-col gap-6">
      {/* Top Header & Velocity Configuration */}
      <section className="card-minimal bg-dark-900/80 border-cyan-500/30">
        <div className="flex flex-col sm:flex-row justify-between items-start sm:items-center gap-4 pb-4 border-b border-slate-800">
          <div>
            <div className="flex items-center gap-2">
              <SlidersHorizontal className="w-5 h-5 text-cyan-400" />
              <h2 className="text-base font-semibold text-white">Holonomic Mecanum Drive Control</h2>
            </div>
            <p className="text-xs text-slate-400 mt-1">
              Direct /cmd_vel publishing with forward, backward, lateral strafe, and in-place rotation
            </p>
          </div>

          <span className="pill-badge bg-cyan-500/10 text-cyan-400 border-cyan-500/30">
            <span className="w-1.5 h-1.5 rounded-full bg-cyan-400 animate-pulse" />
            <span>Mecanum Holonomic Active</span>
          </span>
        </div>

        {/* Sliders Grid */}
        <div className="grid grid-cols-1 md:grid-cols-2 gap-6 pt-3">
          <div>
            <div className="flex justify-between items-center text-xs mb-2">
              <label htmlFor="linear-speed-slider" className="text-slate-400 font-medium">
                Linear Velocity Limit (m/s):
              </label>
              <span className="font-mono font-bold text-cyan-400 bg-cyan-500/10 px-2 py-0.5 rounded border border-cyan-500/20">
                {linearSpeed.toFixed(2)} m/s
              </span>
            </div>
            <input
              id="linear-speed-slider"
              type="range"
              min="0.05"
              max="0.50"
              step="0.01"
              value={linearSpeed}
              onChange={(e) => setLinearSpeed(parseFloat(e.target.value))}
              className="w-full h-1.5 bg-slate-800 rounded-lg appearance-none cursor-pointer accent-cyan-400"
            />
            <div className="flex justify-between text-[10px] text-slate-500 font-mono mt-1">
              <span>0.05 m/s</span>
              <span>0.25 m/s</span>
              <span>0.50 m/s</span>
            </div>
          </div>

          <div>
            <div className="flex justify-between items-center text-xs mb-2">
              <label htmlFor="angular-speed-slider" className="text-slate-400 font-medium">
                Angular Velocity Limit (rad/s):
              </label>
              <span className="font-mono font-bold text-cyan-400 bg-cyan-500/10 px-2 py-0.5 rounded border border-cyan-500/20">
                {angularSpeed.toFixed(2)} rad/s
              </span>
            </div>
            <input
              id="angular-speed-slider"
              type="range"
              min="0.10"
              max="1.00"
              step="0.05"
              value={angularSpeed}
              onChange={(e) => setAngularSpeed(parseFloat(e.target.value))}
              className="w-full h-1.5 bg-slate-800 rounded-lg appearance-none cursor-pointer accent-cyan-400"
            />
            <div className="flex justify-between text-[10px] text-slate-500 font-mono mt-1">
              <span>0.10 rad/s</span>
              <span>0.55 rad/s</span>
              <span>1.00 rad/s</span>
            </div>
          </div>
        </div>
      </section>

      {/* Main Grid: D-Pad & Keyboard Layout */}
      <div className="grid grid-cols-1 lg:grid-cols-12 gap-6">
        {/* Left Column: Virtual D-Pad (7 cols) */}
        <article className="lg:col-span-7 card-minimal flex flex-col items-center">
          <div className="w-full flex items-center justify-between pb-3 border-b border-slate-800">
            <div>
              <h3 className="text-sm font-semibold text-slate-200">Virtual Mecanum Motion Pad</h3>
              <p className="text-xs text-slate-400">Click &amp; hold buttons or use WASD keyboard keys</p>
            </div>
            <span className="pill-cyan">8-Directional</span>
          </div>

          {/* 3x3 Grid Pad */}
          <div className="w-full max-w-sm my-6 flex flex-col gap-3">
            {/* Row 1: Diagonals + Forward */}
            <div className="grid grid-cols-3 gap-3">
              <button
                className="p-4 rounded-xl bg-slate-800/80 hover:bg-slate-700/80 text-slate-300 active:scale-95 flex flex-col items-center justify-center border border-slate-700/60 transition-all shadow-sm"
                onMouseDown={() => sendVel(linearSpeed * 0.7, linearSpeed * 0.7, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(linearSpeed * 0.7, linearSpeed * 0.7, 0)}
                onTouchEnd={stopRobot}
                title="Diagonal Forward-Left"
              >
                <ArrowUpLeft className="w-6 h-6 text-slate-400" />
                <span className="text-[10px] font-mono text-slate-500 mt-1">F-LEFT</span>
              </button>

              <button
                className="p-4 rounded-xl bg-cyan-500/10 hover:bg-cyan-500/20 text-cyan-400 active:scale-95 flex flex-col items-center justify-center border border-cyan-500/30 transition-all shadow-sm"
                onMouseDown={() => sendVel(linearSpeed, 0, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(linearSpeed, 0, 0)}
                onTouchEnd={stopRobot}
                title="Forward (W)"
              >
                <ArrowUp className="w-6 h-6" />
                <span className="text-[10px] font-bold mt-1">FORWARD</span>
              </button>

              <button
                className="p-4 rounded-xl bg-slate-800/80 hover:bg-slate-700/80 text-slate-300 active:scale-95 flex flex-col items-center justify-center border border-slate-700/60 transition-all shadow-sm"
                onMouseDown={() => sendVel(linearSpeed * 0.7, -linearSpeed * 0.7, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(linearSpeed * 0.7, -linearSpeed * 0.7, 0)}
                onTouchEnd={stopRobot}
                title="Diagonal Forward-Right"
              >
                <ArrowUpRight className="w-6 h-6 text-slate-400" />
                <span className="text-[10px] font-mono text-slate-500 mt-1">F-RIGHT</span>
              </button>
            </div>

            {/* Row 2: Strafe Left + STOP + Strafe Right */}
            <div className="grid grid-cols-3 gap-3">
              <button
                className="p-4 rounded-xl bg-emerald-500/10 hover:bg-emerald-500/20 text-emerald-400 active:scale-95 flex flex-col items-center justify-center border border-emerald-500/30 transition-all shadow-sm"
                onMouseDown={() => sendVel(0, linearSpeed, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(0, linearSpeed, 0)}
                onTouchEnd={stopRobot}
                title="Strafe Left (A)"
              >
                <ArrowLeft className="w-6 h-6" />
                <span className="text-[10px] font-bold mt-1">STRAFE L</span>
              </button>

              <button
                id="emergency-stop-btn"
                className="p-4 rounded-xl bg-rose-600 hover:bg-rose-500 text-white active:scale-95 flex flex-col items-center justify-center border border-rose-400 shadow-md shadow-rose-600/30 transition-all font-bold"
                onClick={stopRobot}
                title="Emergency Zero Velocity (Space)"
              >
                <Octagon className="w-6 h-6" />
                <span className="text-[11px] font-bold tracking-wider mt-1">STOP</span>
              </button>

              <button
                className="p-4 rounded-xl bg-emerald-500/10 hover:bg-emerald-500/20 text-emerald-400 active:scale-95 flex flex-col items-center justify-center border border-emerald-500/30 transition-all shadow-sm"
                onMouseDown={() => sendVel(0, -linearSpeed, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(0, -linearSpeed, 0)}
                onTouchEnd={stopRobot}
                title="Strafe Right (D)"
              >
                <ArrowRight className="w-6 h-6" />
                <span className="text-[10px] font-bold mt-1">STRAFE R</span>
              </button>
            </div>

            {/* Row 3: Diagonals + Backward */}
            <div className="grid grid-cols-3 gap-3">
              <button
                className="p-4 rounded-xl bg-slate-800/80 hover:bg-slate-700/80 text-slate-300 active:scale-95 flex flex-col items-center justify-center border border-slate-700/60 transition-all shadow-sm"
                onMouseDown={() => sendVel(-linearSpeed * 0.7, linearSpeed * 0.7, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(-linearSpeed * 0.7, linearSpeed * 0.7, 0)}
                onTouchEnd={stopRobot}
                title="Diagonal Backward-Left"
              >
                <ArrowDownLeft className="w-6 h-6 text-slate-400" />
                <span className="text-[10px] font-mono text-slate-500 mt-1">B-LEFT</span>
              </button>

              <button
                className="p-4 rounded-xl bg-cyan-500/10 hover:bg-cyan-500/20 text-cyan-400 active:scale-95 flex flex-col items-center justify-center border border-cyan-500/30 transition-all shadow-sm"
                onMouseDown={() => sendVel(-linearSpeed, 0, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(-linearSpeed, 0, 0)}
                onTouchEnd={stopRobot}
                title="Reverse (S)"
              >
                <ArrowDown className="w-6 h-6" />
                <span className="text-[10px] font-bold mt-1">REVERSE</span>
              </button>

              <button
                className="p-4 rounded-xl bg-slate-800/80 hover:bg-slate-700/80 text-slate-300 active:scale-95 flex flex-col items-center justify-center border border-slate-700/60 transition-all shadow-sm"
                onMouseDown={() => sendVel(-linearSpeed * 0.7, -linearSpeed * 0.7, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(-linearSpeed * 0.7, -linearSpeed * 0.7, 0)}
                onTouchEnd={stopRobot}
                title="Diagonal Backward-Right"
              >
                <ArrowDownRight className="w-6 h-6 text-slate-400" />
                <span className="text-[10px] font-mono text-slate-500 mt-1">B-RIGHT</span>
              </button>
            </div>

            {/* In-Place Rotation Row */}
            <div className="grid grid-cols-2 gap-3 mt-1">
              <button
                className="p-3.5 rounded-xl bg-amber-500/10 hover:bg-amber-500/20 text-amber-400 active:scale-95 flex items-center justify-center gap-2 border border-amber-500/30 transition-all shadow-sm font-semibold text-xs"
                onMouseDown={() => sendVel(0, 0, angularSpeed)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(0, 0, angularSpeed)}
                onTouchEnd={stopRobot}
                title="Turn Counter-Clockwise (Q)"
              >
                <RotateCcw className="w-4 h-4" />
                <span>Turn Left (Q)</span>
              </button>

              <button
                className="p-3.5 rounded-xl bg-amber-500/10 hover:bg-amber-500/20 text-amber-400 active:scale-95 flex items-center justify-center gap-2 border border-amber-500/30 transition-all shadow-sm font-semibold text-xs"
                onMouseDown={() => sendVel(0, 0, -angularSpeed)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(0, 0, -angularSpeed)}
                onTouchEnd={stopRobot}
                title="Turn Clockwise (E)"
              >
                <RotateCw className="w-4 h-4" />
                <span>Turn Right (E)</span>
              </button>
            </div>
          </div>
        </article>

        {/* Right Column: Live Velocity & Keyboard Table (5 cols) */}
        <div className="lg:col-span-5 flex flex-col gap-6">
          {/* Active Command Output */}
          <article className="card-minimal">
            <div className="flex items-center justify-between pb-3 border-b border-slate-800">
              <div className="flex items-center gap-2">
                <Activity className="w-4 h-4 text-cyan-400" />
                <h3 className="text-sm font-semibold text-slate-200">Active Velocity Command</h3>
              </div>
              <span className="pill-badge bg-slate-800 text-slate-400 border-slate-700">/cmd_vel</span>
            </div>

            <div className="grid grid-cols-3 gap-3 pt-3">
              <div className="p-3 bg-dark-950/60 border border-slate-800/80 rounded-lg">
                <div className="text-[10px] uppercase font-bold text-slate-400 tracking-wider">Linear X</div>
                <div className="text-base font-bold font-mono text-cyan-400 mt-0.5">{activeCmd.vx.toFixed(2)} m/s</div>
              </div>

              <div className="p-3 bg-dark-950/60 border border-slate-800/80 rounded-lg">
                <div className="text-[10px] uppercase font-bold text-slate-400 tracking-wider">Linear Y</div>
                <div className="text-base font-bold font-mono text-emerald-400 mt-0.5">{activeCmd.vy.toFixed(2)} m/s</div>
              </div>

              <div className="p-3 bg-dark-950/60 border border-slate-800/80 rounded-lg">
                <div className="text-[10px] uppercase font-bold text-slate-400 tracking-wider">Angular Z</div>
                <div className="text-base font-bold font-mono text-amber-400 mt-0.5">{activeCmd.wz.toFixed(2)} rad/s</div>
              </div>
            </div>
          </article>

          {/* Keyboard Shortcuts Card */}
          <article className="card-minimal">
            <div className="flex items-center justify-between pb-3 border-b border-slate-800">
              <div className="flex items-center gap-2">
                <Keyboard className="w-4 h-4 text-slate-400" />
                <h3 className="text-sm font-semibold text-slate-200">Keyboard Teleop Shortcuts</h3>
              </div>
              <label className="flex items-center gap-1.5 text-xs text-slate-400 cursor-pointer">
                <input
                  type="checkbox"
                  checked={keyboardActive}
                  onChange={(e) => setKeyboardActive(e.target.checked)}
                  className="rounded bg-dark-850 border-slate-700 text-cyan-500 focus:ring-0"
                />
                <span>Active</span>
              </label>
            </div>

            <div className="pt-3 space-y-2 text-xs">
              <div className="flex items-center justify-between p-2 rounded-lg bg-dark-950/60 border border-slate-800/60">
                <span className="text-slate-300">Drive Forward</span>
                <kbd className="px-2 py-0.5 bg-slate-800 rounded text-slate-200 font-mono border border-slate-700">W</kbd>
              </div>

              <div className="flex items-center justify-between p-2 rounded-lg bg-dark-950/60 border border-slate-800/60">
                <span className="text-slate-300">Drive Backward</span>
                <kbd className="px-2 py-0.5 bg-slate-800 rounded text-slate-200 font-mono border border-slate-700">S</kbd>
              </div>

              <div className="flex items-center justify-between p-2 rounded-lg bg-dark-950/60 border border-slate-800/60">
                <span className="text-slate-300">Strafe Sideways Left</span>
                <kbd className="px-2 py-0.5 bg-slate-800 rounded text-slate-200 font-mono border border-slate-700">A</kbd>
              </div>

              <div className="flex items-center justify-between p-2 rounded-lg bg-dark-950/60 border border-slate-800/60">
                <span className="text-slate-300">Strafe Sideways Right</span>
                <kbd className="px-2 py-0.5 bg-slate-800 rounded text-slate-200 font-mono border border-slate-700">D</kbd>
              </div>

              <div className="flex items-center justify-between p-2 rounded-lg bg-dark-950/60 border border-slate-800/60">
                <span className="text-slate-300">Rotate In-Place Left</span>
                <kbd className="px-2 py-0.5 bg-slate-800 rounded text-slate-200 font-mono border border-slate-700">Q</kbd>
              </div>

              <div className="flex items-center justify-between p-2 rounded-lg bg-dark-950/60 border border-slate-800/60">
                <span className="text-slate-300">Rotate In-Place Right</span>
                <kbd className="px-2 py-0.5 bg-slate-800 rounded text-slate-200 font-mono border border-slate-700">E</kbd>
              </div>

              <div className="flex items-center justify-between p-2 rounded-lg bg-rose-500/10 border border-rose-500/30">
                <span className="text-rose-300 font-medium">Emergency Zero Velocity</span>
                <kbd className="px-2 py-0.5 bg-rose-900/60 rounded text-rose-200 font-mono border border-rose-700">Space</kbd>
              </div>
            </div>
          </article>
        </div>
      </div>
    </div>
  );
}
