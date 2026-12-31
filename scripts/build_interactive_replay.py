#!/usr/bin/env python3
"""Build a self-contained, zero-dependency interactive 3D Wind-Wall + Drone HTML5 Replay Cockpit.

Uses a crisp white-and-blue editorial engineering theme inspired by BreakPoint.
Embeds real 30 Hz Simulink telemetry from results/replay_data.json into
docs/interactive_replay/gustbreak_3d_replay.html so judges can open it offline
in any browser (or GitHub Pages) with zero build steps or external CDNs.
"""

import json
from pathlib import Path

REPO_DIR = Path(__file__).resolve().parent.parent
REPLAY_JSON = REPO_DIR / "results" / "replay_data.json"
OUT_HTML = REPO_DIR / "docs" / "interactive_replay" / "gustbreak_3d_replay.html"


HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>GustBreak · Interactive 3D Wind-Wall &amp; Drone Simulink Replay</title>
<style>
  :root {
    --bg: #f3f6fb;
    --bg-top: #f7faff;
    --surface: #ffffff;
    --surface-soft: #f6f9ff;
    --line: #d8e5f5;
    --line-strong: #bfd2ee;
    --ink: #102b51;
    --muted: #536e92;
    --blue: #075cda;
    --blue-mid: #2f6fe8;
    --blue-soft: #eaf2ff;
    --green: #02846b;
    --green-soft: #e6f8f1;
    --red: #c81e3a;
    --red-soft: #fff0f2;
    --amber: #b45309;
    --amber-soft: #fff7e6;
    --shadow: 0 6px 22px rgba(19, 71, 140, 0.06);
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background: linear-gradient(180deg, var(--bg-top) 0%, var(--bg) 100%);
    color: var(--ink);
    font-family: -apple-system, BlinkMacSystemFont, "SF Pro Text", "Segoe UI", Roboto, sans-serif;
    font-variant-numeric: tabular-nums;
    display: flex;
    flex-direction: column;
    min-height: 100vh;
  }
  header {
    background: var(--surface);
    border-bottom: 1px solid var(--line);
    box-shadow: 0 2px 12px rgba(16, 43, 81, 0.04);
    position: sticky;
    top: 0;
    z-index: 10;
  }
  .hdr-inner {
    max-width: 1520px;
    margin: 0 auto;
    padding: 14px 24px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 16px;
    flex-wrap: wrap;
  }
  .brand-wrap { display: flex; align-items: center; gap: 14px; }
  .logo-mark {
    width: 38px;
    height: 38px;
    border-radius: 10px;
    background: linear-gradient(135deg, #075cda 0%, #3459e6 100%);
    display: grid;
    place-items: center;
    color: #fff;
    box-shadow: 0 4px 12px rgba(7, 92, 218, 0.25);
    flex: none;
  }
  .brand { display: flex; flex-direction: column; gap: 2px; }
  .brand h1 { font-size: 17px; font-weight: 750; letter-spacing: -0.2px; color: var(--ink); }
  .brand span { font-size: 12px; color: var(--muted); }
  .controls { display: flex; align-items: center; gap: 8px; flex-wrap: wrap; }
  select, button {
    background: var(--surface);
    color: var(--ink);
    border: 1px solid var(--line-strong);
    border-radius: 9px;
    padding: 8px 13px;
    font-size: 13px;
    font-weight: 600;
    cursor: pointer;
    transition: border-color 0.15s, background-color 0.15s, color 0.15s, box-shadow 0.15s;
  }
  select:hover, button:hover {
    border-color: var(--blue);
    color: var(--blue);
    background: var(--surface-soft);
  }
  button.primary {
    background: var(--blue);
    border-color: var(--blue);
    color: #ffffff;
    box-shadow: 0 2px 8px rgba(7, 92, 218, 0.22);
  }
  button.primary:hover {
    background: #064db8;
    border-color: #064db8;
    color: #ffffff;
  }
  .page {
    max-width: 1520px;
    width: 100%;
    margin: 0 auto;
    padding: 18px 24px 28px;
    display: flex;
    flex-direction: column;
    gap: 16px;
    flex: 1;
  }
  main {
    display: grid;
    grid-template-columns: 1.52fr 1fr;
    gap: 16px;
    align-items: start;
  }
  @media (max-width: 1100px) { main { grid-template-columns: 1fr; } }
  .card {
    background: var(--surface);
    border: 1px solid var(--line);
    border-radius: 14px;
    padding: 16px;
    box-shadow: var(--shadow);
    display: flex;
    flex-direction: column;
    gap: 11px;
  }
  .card-hdr {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 10px;
    font-size: 14px;
    font-weight: 700;
    color: var(--ink);
    padding-bottom: 10px;
    border-bottom: 1px solid #ebf1fa;
  }
  .badge {
    font-size: 11.5px;
    font-weight: 650;
    padding: 4px 10px;
    border-radius: 999px;
    background: var(--blue-soft);
    color: var(--blue);
    border: 1px solid #c9dfff;
    white-space: nowrap;
  }
  .badge.green { background: var(--green-soft); color: var(--green); border-color: #b4e8d8; }
  .badge.red { background: var(--red-soft); color: var(--red); border-color: #fecdd3; }
  canvas {
    width: 100%;
    border-radius: 10px;
    background: #fafdff;
    border: 1px solid #e1ebf8;
    display: block;
  }
  .scrubber {
    display: flex;
    align-items: center;
    gap: 12px;
    font-size: 12px;
    font-weight: 600;
    color: var(--muted);
    background: var(--surface-soft);
    border: 1px solid var(--line);
    border-radius: 10px;
    padding: 8px 12px;
  }
  input[type="range"] { flex: 1; accent-color: var(--blue); cursor: pointer; }
  .kpi-grid {
    display: grid;
    grid-template-columns: repeat(2, 1fr);
    gap: 10px;
  }
  .kpi {
    background: var(--surface);
    border: 1px solid var(--line);
    border-radius: 12px;
    padding: 12px 14px;
    box-shadow: var(--shadow);
  }
  .kpi .lbl { font-size: 11.5px; font-weight: 600; color: var(--muted); }
  .kpi .val { font-size: 20px; font-weight: 780; margin-top: 4px; letter-spacing: -0.3px; }
  .val.green { color: var(--green); }
  .val.red { color: var(--red); }
  .val.blue { color: var(--blue); }
  .val.amber { color: var(--amber); }
  .right-col { display: flex; flex-direction: column; gap: 14px; }
  .heat-wrap { display: grid; grid-template-columns: 184px 1fr; gap: 12px; align-items: center; }
  @media (max-width: 560px) { .heat-wrap { grid-template-columns: 1fr; } }
  .legend-row {
    display: flex;
    gap: 16px;
    font-size: 12px;
    color: var(--muted);
    flex-wrap: wrap;
    padding: 2px 2px 0;
  }
  .legend-row b { color: var(--ink); font-weight: 650; }
  .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 6px; vertical-align: middle; }
  .mini-legend {
    display: flex;
    gap: 14px;
    font-size: 11.5px;
    color: var(--muted);
    flex-wrap: wrap;
  }
  .audit-grid {
    display: grid;
    grid-template-columns: 1.5fr 1fr;
    gap: 16px;
  }
  @media (max-width: 1100px) { .audit-grid { grid-template-columns: 1fr; } }
  table {
    width: 100%;
    border-collapse: collapse;
    font-size: 12.5px;
  }
  th, td {
    text-align: left;
    padding: 8px 10px;
    border-bottom: 1px solid #ebf1fa;
  }
  th {
    font-size: 11.5px;
    letter-spacing: 0.2px;
    color: var(--muted);
    background: var(--surface-soft);
    font-weight: 700;
  }
  td.num, th.num { text-align: right; }
  .pill {
    display: inline-block;
    padding: 2px 8px;
    border-radius: 6px;
    font-size: 11px;
    font-weight: 650;
  }
  .pill.pass { background: var(--green-soft); color: var(--green); }
  .pill.fail { background: var(--red-soft); color: var(--red); }
  .pill.cloud { background: var(--blue-soft); color: var(--blue); }
  footer {
    max-width: 1520px;
    width: 100%;
    margin: 0 auto;
    padding: 0 24px 20px;
    display: flex;
    justify-content: space-between;
    flex-wrap: wrap;
    gap: 8px;
    font-size: 12px;
    color: var(--muted);
  }
</style>
</head>
<body>
<header>
  <div class="hdr-inner">
    <div class="brand-wrap">
      <div class="logo-mark" aria-hidden="true">
        <svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round">
          <path d="M3 8h11a3 3 0 1 0-3-3"/>
          <path d="M3 12h15a3 3 0 1 1-3 3"/>
          <path d="M3 16h8a2.5 2.5 0 1 1-2.5 2.5"/>
        </svg>
      </div>
      <div class="brand">
        <h1>GustBreak · Interactive 3D Wind-Wall &amp; Minidrone Simulink Replay</h1>
        <span>MathWorks Global Student Challenge 2026 (Drones) · Offline 30 Hz Simulink Telemetry Cockpit</span>
      </div>
    </div>
    <div class="controls">
      <select id="scenarioSelect" data-testid="scenario-select" aria-label="Select scenario"></select>
      <button id="playBtn" class="primary" data-testid="play-btn">Pause</button>
      <button id="resetBtn" data-testid="reset-btn">Reset</button>
      <select id="speedSelect" data-testid="speed-select" aria-label="Playback speed">
        <option value="0.5">0.5×</option>
        <option value="1" selected>1.0×</option>
        <option value="1.5">1.5×</option>
      </select>
    </div>
  </div>
</header>

<div class="page">
  <main>
    <section class="card">
      <div class="card-hdr">
        <span id="arenaTitle">3D Wind-Wall Co-Simulation Arena</span>
        <span class="badge" id="timeBadge">t = 0.00 s</span>
      </div>
      <canvas id="arena3d" width="900" height="540"></canvas>
      <div class="legend-row">
        <span><i class="dot" style="background:#c81e3a"></i><b id="legA">Baseline / Before Patch</b></span>
        <span><i class="dot" style="background:#02846b"></i><b id="legB">Geo-LESO / After Patch</b></span>
        <span><i class="dot" style="background:#075cda"></i>8×8 Staggered Wind-Wall Streamlines</span>
        <span><i class="dot" style="background:#d97706"></i>Target Reference</span>
      </div>
      <div class="scrubber">
        <span>0.0 s</span>
        <input type="range" id="timeSlider" min="0" max="100" value="0" aria-label="Timeline scrubber">
        <span id="durLabel">8.0 s</span>
      </div>
    </section>

    <section class="right-col">
      <div class="kpi-grid">
        <div class="kpi"><div class="lbl" id="kpiALbl">Controller A RMSE</div><div class="val red" id="kpiAVal">--</div></div>
        <div class="kpi"><div class="lbl" id="kpiBLbl">Controller B RMSE</div><div class="val green" id="kpiBVal">--</div></div>
        <div class="kpi"><div class="lbl">Live Wind-Wall Pitot (Stag / Sync)</div><div class="val blue" id="kpiWindVal">--</div></div>
        <div class="kpi"><div class="lbl">Wind-Wall Rise Speedup</div><div class="val amber" id="kpiSpdVal">--</div></div>
      </div>

      <div class="card">
        <div class="card-hdr">
          <span>8×8 Programmable Fan Wall Heatmap &amp; Pitot Scope</span>
          <span class="badge" id="pitotBadge">0.0 m/s</span>
        </div>
        <div class="heat-wrap">
          <canvas id="wallHeat" width="184" height="184"></canvas>
          <canvas id="windScope" width="340" height="184"></canvas>
        </div>
        <div class="mini-legend">
          <span><i class="dot" style="background:#075cda"></i>Staggered 2×2 Pitot</span>
          <span><i class="dot" style="background:#d97706"></i>Synchronous 1×1 Baseline</span>
        </div>
      </div>

      <div class="card">
        <div class="card-hdr">
          <span>Real-Time LESO Wind-Force Tracking</span>
          <span class="badge green" id="forceBadge">0 mN</span>
        </div>
        <canvas id="forceScope" width="520" height="175"></canvas>
        <div class="mini-legend">
          <span><i class="dot" style="background:#1e3a8a"></i>True Aerodynamic Force F_x (mN)</span>
          <span><i class="dot" style="background:#02846b"></i>Dual-LESO Estimated Force F̂_x (mN)</span>
        </div>
      </div>
    </section>
  </main>

  <section class="audit-grid">
    <div class="card">
      <div class="card-hdr">
        <span>GenAI Red-Team / Blue-Team Chaos Immunity Ledger</span>
        <span class="badge" id="llmBadge">Simulink Oracle Audited</span>
      </div>
      <div style="overflow-x:auto">
        <table id="rbTable">
          <thead>
            <tr>
              <th>Round</th>
              <th>Patch</th>
              <th class="num">CF2X Before</th>
              <th class="num">CF2X After</th>
              <th class="num">Tello After</th>
              <th class="num">MPS</th>
              <th>Gateway</th>
            </tr>
          </thead>
          <tbody></tbody>
        </table>
      </div>
    </div>

    <div class="card">
      <div class="card-hdr">
        <span>Compiled ISO C11 Embedded Firmware SIL Parity</span>
        <span class="badge green">clang -std=c11 -O2</span>
      </div>
      <div style="overflow-x:auto">
        <table id="silTable">
          <thead>
            <tr>
              <th>SIL Case</th>
              <th class="num">RMSE</th>
              <th class="num">Max ΔRPM</th>
              <th class="num">Mean (µs)</th>
            </tr>
          </thead>
          <tbody></tbody>
        </table>
      </div>
    </div>
  </section>
</div>

<footer>
  <span>GustBreak · Zero-Extra-Toolbox MATLAB &amp; Simulink R2026b · 100% Synthetic Open-Source Physics</span>
  <span>Self-Contained Offline HTML5 Replay · No External CDN Dependencies</span>
</footer>

<script>
const REPLAY_DATA = __REPLAY_JSON_PLACEHOLDER__;

const scKeys = Object.keys(REPLAY_DATA.scenarios);
const sel = document.getElementById("scenarioSelect");
scKeys.forEach(k => {
  const opt = document.createElement("option");
  opt.value = k;
  opt.textContent = REPLAY_DATA.scenarios[k].title;
  sel.appendChild(opt);
});

// Populate GenAI Red/Blue & C11 SIL audit tables
(function populateAudits() {
  const rbRows = Array.isArray(REPLAY_DATA.redblue_summary) ? REPLAY_DATA.redblue_summary : [];
  const rbBody = document.querySelector("#rbTable tbody");
  if (rbRows.length) {
    const firstModel = rbRows[0].llm_model || rbRows[0].gateway_mode || "verified";
    const firstEff = rbRows[0].reasoning_effort ? ` · ${rbRows[0].reasoning_effort}` : "";
    document.getElementById("llmBadge").textContent = `${firstModel}${firstEff}`;
    rbBody.innerHTML = rbRows.map(r => {
      const cfBef = r.cf_before_survived ? `${Number(r.cf_before_rmse_cm).toFixed(2)} cm` : `<span class="pill fail">CRASH</span>`;
      const cfAft = r.cf_after_survived ? `<span class="pill pass">${Number(r.cf_after_rmse_cm).toFixed(2)} cm</span>` : `<span class="pill fail">CRASH</span>`;
      const tlAft = r.tl_after_survived ? `<span class="pill pass">${Number(r.tl_after_rmse_cm).toFixed(2)} cm</span>` : `<span class="pill fail">CRASH</span>`;
      const modeLbl = r.gateway_mode === "live_llm_api" ? "Live API" : "Offline Replay";
      return `<tr>
        <td><b>${r.attack_id}</b></td>
        <td>${r.patch_id}</td>
        <td class="num">${cfBef}</td>
        <td class="num">${cfAft}</td>
        <td class="num">${tlAft}</td>
        <td class="num"><b>${Number(r.mission_preservation_score).toFixed(3)}</b></td>
        <td><span class="pill cloud">${modeLbl}</span></td>
      </tr>`;
    }).join("");
  }

  const silRows = Array.isArray(REPLAY_DATA.sil_summary) ? REPLAY_DATA.sil_summary : [];
  const silBody = document.querySelector("#silTable tbody");
  if (silRows.length) {
    silBody.innerHTML = silRows.map(s => `<tr>
      <td><b>${s.case_tag || s.case_name || s.drone}</b></td>
      <td class="num">${Number(s.sim_rmse_cm).toFixed(2)} cm</td>
      <td class="num">${Number(s.max_rpm_err).toFixed(3)}</td>
      <td class="num"><span class="pill pass">${Number(s.mean_tick_us).toFixed(2)} µs</span></td>
    </tr>`).join("");
  }
})();

let curKey = scKeys[0];
let frameIdx = 0;
let playing = true;
let speed = 1.0;
let lastTs = performance.now();

const c3d = document.getElementById("arena3d");
const ctx3 = c3d.getContext("2d");
const cHeat = document.getElementById("wallHeat");
const ctxH = cHeat.getContext("2d");
const cWind = document.getElementById("windScope");
const ctxW = cWind.getContext("2d");
const cForce = document.getElementById("forceScope");
const ctxF = cForce.getContext("2d");
const slider = document.getElementById("timeSlider");

function qToR(q) {
  let n = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  const w = q[0]/n, x = q[1]/n, y = q[2]/n, z = q[3]/n;
  return [
    [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y)],
    [2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x)],
    [2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)]
  ];
}

function project(x, y, z, yawCam) {
  const ca = Math.cos(yawCam), sa = Math.sin(yawCam);
  const xr =  ca * x + sa * y;
  const yr = -sa * x + ca * y;
  const pitch = 0.36;
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const yp = yr * cp - (z - 0.98) * sp;
  const zp = yr * sp + (z - 0.98) * cp;
  const scale = 475 / (3.85 - yp * 0.55);
  return [c3d.width * 0.53 + xr * scale, c3d.height * 0.56 - zp * scale];
}

function drawQuad(pos, quat, color, yawCam) {
  const R = qToR(quat);
  const L = 0.145 / Math.SQRT2;
  const arms = [[L,-L,0],[-L,-L,0],[-L,L,0],[L,L,0]];
  const pts = arms.map(a => {
    const wx = pos[0] + R[0][0]*a[0] + R[0][1]*a[1];
    const wy = pos[1] + R[1][0]*a[0] + R[1][1]*a[1];
    const wz = Math.max(0.02, pos[2] + R[2][0]*a[0] + R[2][1]*a[1]);
    return project(wx, wy, wz, yawCam);
  });
  // Soft shadow drop on ground z=0
  const sh = project(pos[0], pos[1], 0.0, yawCam);
  ctx3.fillStyle = "rgba(16, 43, 81, 0.10)";
  ctx3.beginPath(); ctx3.ellipse(sh[0], sh[1], 14, 6, 0, 0, Math.PI * 2); ctx3.fill();

  ctx3.strokeStyle = color;
  ctx3.lineWidth = 3.4;
  ctx3.lineCap = "round";
  ctx3.beginPath();
  ctx3.moveTo(pts[0][0], pts[0][1]); ctx3.lineTo(pts[2][0], pts[2][1]);
  ctx3.moveTo(pts[1][0], pts[1][1]); ctx3.lineTo(pts[3][0], pts[3][1]);
  ctx3.stroke();
  pts.forEach(p => {
    ctx3.fillStyle = color;
    ctx3.beginPath(); ctx3.arc(p[0], p[1], 4.8, 0, Math.PI*2); ctx3.fill();
    ctx3.strokeStyle = "#ffffff";
    ctx3.lineWidth = 1.4;
    ctx3.stroke();
  });
  // Thrust vector arrow (+b3)
  const p0 = project(pos[0], pos[1], Math.max(0.02, pos[2]), yawCam);
  const p1 = project(pos[0]+0.17*R[0][2], pos[1]+0.17*R[1][2], Math.max(0.02, pos[2]+0.17*R[2][2]), yawCam);
  ctx3.strokeStyle = "#075cda";
  ctx3.lineWidth = 2.2;
  ctx3.beginPath(); ctx3.moveTo(p0[0], p0[1]); ctx3.lineTo(p1[0], p1[1]); ctx3.stroke();
}

// White-to-Royal-Blue aerodynamic heatmap ramp
function heatColor(norm) {
  const v = Math.max(0, Math.min(1, norm));
  const r = Math.round(234 - 220 * Math.pow(v, 0.85));
  const g = Math.round(243 - 170 * Math.pow(v, 0.95));
  const b = Math.round(255 - 45 * Math.pow(v, 1.1));
  return `rgb(${r},${g},${b})`;
}

function renderScope(ctx, w, h, tArr, seriesList, yMin, yMax, curIdx, unitLabel) {
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = "#ffffff"; ctx.fillRect(0, 0, w, h);
  const padL = 38, padR = 10, padT = 12, padB = 18;
  const pw = w - padL - padR, ph = h - padT - padB;

  ctx.strokeStyle = "#e6eef9"; ctx.lineWidth = 1;
  ctx.fillStyle = "#6c82a3"; ctx.font = "600 10px -apple-system, sans-serif";
  for (let i = 0; i <= 4; i++) {
    const gy = padT + (ph * i) / 4;
    ctx.beginPath(); ctx.moveTo(padL, gy); ctx.lineTo(w - padR, gy); ctx.stroke();
    const yVal = yMax - ((yMax - yMin) * i) / 4;
    ctx.fillText(`${Math.round(yVal)}`, 4, gy + 3);
  }
  ctx.fillStyle = "#536e92";
  ctx.fillText(unitLabel, padL + 4, padT + 10);

  const N = tArr.length;
  // Faint full-horizon ghost preview so scopes immediately read cleanly even near t = 0
  seriesList.forEach(s => {
    ctx.save();
    ctx.globalAlpha = 0.22;
    ctx.strokeStyle = s.color;
    ctx.lineWidth = 1.4;
    ctx.setLineDash(s.dash || []);
    ctx.beginPath();
    for (let i = 0; i < N; i++) {
      const px = padL + (i / Math.max(1, N - 1)) * pw;
      const py = padT + ph - ((s.data[i] - yMin) / Math.max(1e-6, yMax - yMin)) * ph;
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.restore();
  });
  // Active live-traced waveform up to curIdx
  seriesList.forEach(s => {
    ctx.strokeStyle = s.color;
    ctx.lineWidth = s.width || 2.1;
    ctx.setLineDash(s.dash || []);
    ctx.beginPath();
    for (let i = 0; i <= curIdx; i++) {
      const px = padL + (i / Math.max(1, N - 1)) * pw;
      const py = padT + ph - ((s.data[i] - yMin) / Math.max(1e-6, yMax - yMin)) * ph;
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }
    ctx.stroke();
  });
  ctx.setLineDash([]);
}

function render() {
  const sc = REPLAY_DATA.scenarios[curKey];
  const N = sc.t.length;
  const k = Math.min(N - 1, Math.max(0, Math.floor(frameIdx)));
  const tNow = sc.t[k];
  const uStag = sc.pitot_stag[k];
  const uSync = sc.pitot_sync[k];
  const yawCam = 0.58 + 0.14 * Math.sin(tNow * 0.4);

  document.getElementById("arenaTitle").textContent = sc.title;
  document.getElementById("timeBadge").textContent = `t = ${tNow.toFixed(2)} s`;
  document.getElementById("durLabel").textContent = `${sc.t[N-1].toFixed(1)} s`;
  document.getElementById("legA").textContent = sc.label_a;
  document.getElementById("legB").textContent = sc.label_b;
  document.getElementById("kpiALbl").textContent = sc.label_a;
  document.getElementById("kpiBLbl").textContent = sc.label_b;
  document.getElementById("kpiAVal").textContent = sc.survived_a ? `${sc.rmse_a.toFixed(2)} cm` : `CRASH (${sc.rmse_a.toFixed(1)} cm)`;
  document.getElementById("kpiBVal").textContent = sc.survived_b ? `${sc.rmse_b.toFixed(2)} cm` : `CRASH`;
  document.getElementById("kpiWindVal").textContent = `${uStag.toFixed(1)} / ${uSync.toFixed(1)} m/s`;
  document.getElementById("kpiSpdVal").textContent = (sc.speedup_x && !isNaN(sc.speedup_x)) ? `${sc.speedup_x.toFixed(2)}× faster` : "Dynamic";
  document.getElementById("pitotBadge").textContent = `${uStag.toFixed(2)} m/s`;
  document.getElementById("forceBadge").textContent = `F̂_x = ${sc.f_hat_x[k].toFixed(1)} mN`;
  slider.max = N - 1;
  slider.value = k;

  // 1. 3D Canvas (Bright Ice-White Aerospace Arena)
  ctx3.clearRect(0, 0, c3d.width, c3d.height);
  const grad = ctx3.createLinearGradient(0, 0, 0, c3d.height);
  grad.addColorStop(0, "#f5f9ff");
  grad.addColorStop(1, "#ffffff");
  ctx3.fillStyle = grad;
  ctx3.fillRect(0, 0, c3d.width, c3d.height);

  // Ground plane subtle fill & grid z = 0
  const gCorners = [
    project(-1.2, -1.2, 0, yawCam), project(1.2, -1.2, 0, yawCam),
    project(1.2, 1.2, 0, yawCam),  project(-1.2, 1.2, 0, yawCam)
  ];
  ctx3.fillStyle = "rgba(227, 237, 252, 0.42)";
  ctx3.beginPath();
  ctx3.moveTo(gCorners[0][0], gCorners[0][1]);
  for (let i = 1; i < 4; i++) ctx3.lineTo(gCorners[i][0], gCorners[i][1]);
  ctx3.closePath(); ctx3.fill();

  ctx3.strokeStyle = "#d1e0f5"; ctx3.lineWidth = 1;
  for (let g = -1.2; g <= 1.21; g += 0.4) {
    let p1 = project(-1.2, g, 0, yawCam), p2 = project(1.2, g, 0, yawCam);
    ctx3.beginPath(); ctx3.moveTo(p1[0], p1[1]); ctx3.lineTo(p2[0], p2[1]); ctx3.stroke();
    p1 = project(g, -1.2, 0, yawCam); p2 = project(g, 1.2, 0, yawCam);
    ctx3.beginPath(); ctx3.moveTo(p1[0], p1[1]); ctx3.lineTo(p2[0], p2[1]); ctx3.stroke();
  }

  // 8x8 Wind-Wall Plane at x = -1.15 m
  for (let r = 0; r < 8; r++) {
    for (let c = 0; c < 8; c++) {
      const y0 = -1.0 + (c / 8) * 2.0, y1 = -1.0 + ((c+1) / 8) * 2.0;
      const z0 =  0.2 + (r / 8) * 1.8, z1 =  0.2 + ((r+1) / 8) * 1.8;
      const vCell = uStag * (0.9 + 0.1 * ((r+c)%2)) / 10.0;
      const q0 = project(-1.15, y0, z0, yawCam), q1 = project(-1.15, y1, z0, yawCam);
      const q2 = project(-1.15, y1, z1, yawCam), q3 = project(-1.15, y0, z1, yawCam);
      ctx3.fillStyle = heatColor(vCell);
      ctx3.globalAlpha = 0.65;
      ctx3.beginPath();
      ctx3.moveTo(q0[0], q0[1]); ctx3.lineTo(q1[0], q1[1]);
      ctx3.lineTo(q2[0], q2[1]); ctx3.lineTo(q3[0], q3[1]); ctx3.closePath();
      ctx3.fill();
      ctx3.globalAlpha = 0.7;
      ctx3.strokeStyle = "#8cb4ec"; ctx3.lineWidth = 0.8; ctx3.stroke();
    }
  }
  ctx3.globalAlpha = 1.0;

  // Wind-Wall label
  const lblPt = project(-1.15, 0, 2.12, yawCam);
  ctx3.fillStyle = "#075cda";
  ctx3.font = "700 12px -apple-system, sans-serif";
  ctx3.textAlign = "center";
  ctx3.fillText("8×8 Programmable Wind-Wall", lblPt[0], lblPt[1]);
  ctx3.textAlign = "left";

  // Animated wind streamlines
  ctx3.strokeStyle = "rgba(7, 92, 218, 0.45)";
  ctx3.lineWidth = 1.7;
  [-0.6, 0, 0.6].forEach(ry => {
    [0.6, 1.15, 1.65].forEach(rz => {
      const x0 = -1.1 + ((tNow * Math.max(0.8, 0.45 * uStag) + 0.35*(ry+rz) + 5) % 2.1);
      const a = project(x0, ry, rz, yawCam), b = project(x0 + 0.25, ry, rz, yawCam);
      ctx3.beginPath(); ctx3.moveTo(a[0], a[1]); ctx3.lineTo(b[0], b[1]); ctx3.stroke();
    });
  });

  // Reference path & A/B trails
  const drawTrail = (arr, col, dash, upto, lw) => {
    ctx3.strokeStyle = col; ctx3.lineWidth = lw; ctx3.setLineDash(dash);
    ctx3.beginPath();
    for (let i = 0; i <= upto; i++) {
      const p = project(arr[i][0], arr[i][1], Math.max(0, arr[i][2]), yawCam);
      if (i === 0) ctx3.moveTo(p[0], p[1]); else ctx3.lineTo(p[0], p[1]);
    }
    ctx3.stroke(); ctx3.setLineDash([]);
  };
  drawTrail(sc.pos_ref, "rgba(217, 119, 6, 0.72)", [5, 4], N - 1, 1.9);
  drawTrail(sc.pos_a, "rgba(200, 30, 58, 0.80)", [6, 4], k, 2.2);
  drawTrail(sc.pos_b, "rgba(2, 132, 107, 0.95)", [], k, 2.6);

  drawQuad(sc.pos_a[k], sc.quat_a[k], "#c81e3a", yawCam);
  drawQuad(sc.pos_b[k], sc.quat_b[k], "#02846b", yawCam);

  // 2. 8x8 Fan Wall Heatmap (Clean White-to-Royal-Blue cells)
  ctxH.clearRect(0, 0, cHeat.width, cHeat.height);
  ctxH.fillStyle = "#f5f9ff"; ctxH.fillRect(0, 0, cHeat.width, cHeat.height);
  const cell = cHeat.width / 8;
  for (let r = 0; r < 8; r++) {
    for (let c = 0; c < 8; c++) {
      const pId = (r % 2) * 2 + (c % 2);
      const pulse = 0.08 * Math.sin(tNow * 6.0 + pId * 1.4);
      const val = (uStag / 10.0) * (0.92 + 0.14 * (1 - r / 7)) + pulse;
      ctxH.fillStyle = heatColor(val);
      ctxH.fillRect(c * cell + 1, r * cell + 1, cell - 2, cell - 2);
      ctxH.fillStyle = val > 0.52 ? "rgba(255,255,255,0.92)" : "rgba(16,43,81,0.75)";
      ctxH.font = "700 9px ui-monospace, monospace";
      ctxH.fillText(`P${pId+1}`, c * cell + 4, r * cell + 13);
    }
  }

  // 3. Wind-Wall Scope (Staggered Royal Blue vs Sync Amber)
  renderScope(ctxW, cWind.width, cWind.height, sc.t, [
    { data: sc.pitot_sync, color: "#d97706", dash: [5, 4], width: 1.9 },
    { data: sc.pitot_stag, color: "#075cda", width: 2.5 }
  ], 0, 10.5, k, "m/s");

  // 4. LESO Force Scope (True Navy vs Estimated Emerald F_x)
  const fMax = Math.max(80, ...sc.f_wind_x.map(Math.abs), ...sc.f_hat_x.map(Math.abs)) * 1.15;
  renderScope(ctxF, cForce.width, cForce.height, sc.t, [
    { data: sc.f_wind_x, color: "#1e3a8a", width: 2.1 },
    { data: sc.f_hat_x,  color: "#02846b", dash: [5, 3], width: 2.4 }
  ], -fMax, fMax, k, "mN");
}

function tick(now) {
  const dt = (now - lastTs) / 1000.0;
  lastTs = now;
  if (playing) {
    const sc = REPLAY_DATA.scenarios[curKey];
    frameIdx = (frameIdx + dt * 30.0 * speed) % sc.t.length;
    render();
  }
  requestAnimationFrame(tick);
}

sel.addEventListener("change", () => { curKey = sel.value; frameIdx = 0; render(); });
document.getElementById("playBtn").addEventListener("click", (e) => {
  playing = !playing;
  e.target.textContent = playing ? "Pause" : "Play";
});
document.getElementById("resetBtn").addEventListener("click", () => { frameIdx = 0; render(); });
document.getElementById("speedSelect").addEventListener("change", (e) => { speed = parseFloat(e.target.value); });
slider.addEventListener("input", (e) => { playing = false; document.getElementById("playBtn").textContent = "Play"; frameIdx = parseFloat(e.target.value); render(); });

window.gustBreakReplay = {
  getState: () => ({ scenario: curKey, frame: Math.floor(frameIdx), playing, scenarios: scKeys })
};

render();
requestAnimationFrame(tick);
</script>
</body>
</html>
"""


def main():
    if not REPLAY_JSON.exists():
        raise FileNotFoundError(f"Missing {REPLAY_JSON}; run export_replay_json() in MATLAB first.")
    raw = REPLAY_JSON.read_text(encoding="utf-8").strip()
    json.loads(raw)
    OUT_HTML.parent.mkdir(parents=True, exist_ok=True)
    OUT_HTML.write_text(HTML_TEMPLATE.replace("__REPLAY_JSON_PLACEHOLDER__", raw), encoding="utf-8")
    kb = OUT_HTML.stat().st_size / 1024.0
    print(f"Built self-contained white-blue 3D interactive HTML replay: {OUT_HTML} ({kb:.1f} KB)")


if __name__ == "__main__":
    main()
