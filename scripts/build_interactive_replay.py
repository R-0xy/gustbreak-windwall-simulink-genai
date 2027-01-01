#!/usr/bin/env python3
"""Build a BreakPoint-inspired, self-contained White-Blue 3D Interactive Simulink Replay Cockpit.

Embeds real 30 Hz Simulink telemetry from results/replay_data.json and real cloud
Red/Blue LLM audit records from results/redblue_campaign_trace.json into
docs/interactive_replay/gustbreak_3d_replay.html (zero external CDNs, 100% offline).
"""

import json
from pathlib import Path

REPO_DIR = Path(__file__).resolve().parent.parent
REPLAY_JSON = REPO_DIR / "results" / "replay_data.json"
TRACE_JSON = REPO_DIR / "results" / "redblue_campaign_trace.json"
HALL_JSON = REPO_DIR / "results" / "anti_hallucination_audit.json"
OUT_HTML = REPO_DIR / "docs" / "interactive_replay" / "gustbreak_3d_replay.html"


HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>GustBreak · Interactive 3D Wind-Wall &amp; Minidrone Simulink Replay</title>
<style>
  :root {
    --blue: #075cd6;
    --blue-mid: #1a6ce8;
    --blue-deep: #115394;
    --blue-sky: #0073b9;
    --blue-soft: #eaf3ff;
    --blue-tint: #f3f8ff;
    --ink: #09264e;
    --ink-soft: #12305d;
    --muted: #476381;
    --line: #ccdcf2;
    --line-soft: #e3edf9;
    --surface: #ffffff;
    --green: #02846b;
    --green-soft: #e6f8f1;
    --red: #c81e3a;
    --red-soft: #fff0f2;
    --amber: #b45309;
    --amber-soft: #fff7e6;
    --shadow: 0 8px 28px rgba(9, 38, 78, 0.055);
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background-color: #f7faff;
    background-image: radial-gradient(rgba(24, 112, 204, 0.14) 1.2px, transparent 1.2px);
    background-size: 28px 28px;
    color: var(--ink);
    font-family: -apple-system, BlinkMacSystemFont, "Helvetica Neue", "SF Pro Text", "Segoe UI", sans-serif;
    font-variant-numeric: tabular-nums;
    display: flex;
    flex-direction: column;
    min-height: 100vh;
    -webkit-font-smoothing: antialiased;
  }

  /* BreakPoint-style crisp white masthead */
  header {
    background: rgba(255, 255, 255, 0.96);
    backdrop-filter: blur(10px);
    border-bottom: 1px solid var(--line);
    position: sticky;
    top: 0;
    z-index: 20;
  }
  .masthead {
    max-width: 1560px;
    margin: 0 auto;
    padding: 0 28px;
    min-height: 70px;
    display: flex;
    align-items: stretch;
    justify-content: space-between;
    gap: 18px;
    flex-wrap: wrap;
  }
  .brand-group {
    display: flex;
    align-items: center;
    gap: 14px;
    padding: 12px 0;
  }
  .logo-bars {
    display: flex;
    align-items: flex-end;
    gap: 4px;
    height: 28px;
  }
  .logo-bars i { display: block; width: 6px; border-radius: 2px; }
  .logo-bars i:nth-child(1) { height: 14px; background: var(--blue-sky); }
  .logo-bars i:nth-child(2) { height: 21px; background: var(--ink); }
  .logo-bars i:nth-child(3) { height: 28px; background: var(--blue); }
  .brand-name {
    font-size: 22px;
    font-weight: 800;
    letter-spacing: -0.6px;
    color: var(--ink);
  }
  .brand-sep {
    width: 1.5px;
    height: 24px;
    background: var(--line);
  }
  .brand-sub {
    font-size: 13.5px;
    font-weight: 500;
    color: var(--muted);
  }

  /* BreakPoint-style numbered top tabs with sharp cobalt active underline */
  .scenario-tabs {
    display: flex;
    align-items: stretch;
    gap: 6px;
    flex-wrap: wrap;
  }
  .sc-tab {
    appearance: none;
    background: transparent;
    border: none;
    border-bottom: 3px solid transparent;
    padding: 16px 12px 13px;
    display: inline-flex;
    align-items: center;
    gap: 8px;
    font-family: inherit;
    font-size: 13.5px;
    font-weight: 500;
    color: var(--muted);
    cursor: pointer;
    transition: color 0.16s, border-color 0.16s, background 0.16s;
  }
  .sc-tab:hover { color: var(--ink); background: rgba(7, 92, 214, 0.035); }
  .sc-tab .num {
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 12px;
    font-weight: 700;
    color: #6b86a6;
  }
  .sc-tab.active {
    color: var(--ink);
    font-weight: 700;
    border-bottom-color: var(--blue);
  }
  .sc-tab.active .num { color: var(--blue); }

  .page {
    max-width: 1560px;
    width: 100%;
    margin: 0 auto;
    padding: 18px 28px 30px;
    display: flex;
    flex-direction: column;
    gap: 16px;
    flex: 1;
  }

  /* BreakPoint 5-stage engineering architecture strip */
  .stage-rail {
    background: var(--surface);
    border: 1px solid var(--line);
    border-radius: 14px;
    padding: 12px 18px;
    box-shadow: var(--shadow);
    display: grid;
    grid-template-columns: repeat(5, 1fr);
    gap: 12px;
    align-items: center;
  }
  @media (max-width: 980px) { .stage-rail { grid-template-columns: repeat(2, 1fr); } }
  .stage-node {
    position: relative;
    display: flex;
    align-items: center;
    gap: 10px;
    padding: 9px 12px;
    border-radius: 10px;
    border: 1.5px solid var(--line-soft);
    background: #fafcff;
    transition: border-color 0.2s, background 0.2s, box-shadow 0.2s;
  }
  .stage-node.active {
    border-color: var(--blue);
    background: var(--blue-tint);
    box-shadow: 0 0 0 3px rgba(7, 92, 214, 0.08);
  }
  .stage-dot {
    width: 9px;
    height: 9px;
    border-radius: 50%;
    background: var(--line);
    flex: none;
  }
  .stage-node.active .stage-dot {
    background: var(--blue);
    box-shadow: 0 0 0 4px rgba(7, 92, 214, 0.20);
  }
  .stage-meta { display: flex; flex-direction: column; min-width: 0; }
  .stage-kicker {
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 10.5px;
    font-weight: 700;
    color: var(--muted);
    letter-spacing: 0.3px;
  }
  .stage-node.active .stage-kicker { color: var(--blue); }
  .stage-title {
    font-size: 13px;
    font-weight: 700;
    color: var(--ink);
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }

  /* Main 2-column telemetry stage */
  .main-grid {
    display: grid;
    grid-template-columns: 1.56fr 1fr;
    gap: 16px;
    align-items: stretch;
  }
  @media (max-width: 1120px) { .main-grid { grid-template-columns: 1fr; } }

  .card {
    background: var(--surface);
    border: 1px solid var(--line);
    border-radius: 16px;
    padding: 18px 20px;
    box-shadow: var(--shadow);
    display: flex;
    flex-direction: column;
    gap: 12px;
  }
  .card-hdr {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 12px;
    padding-bottom: 11px;
    border-bottom: 1px solid var(--line-soft);
  }
  .card-title-wrap {
    display: flex;
    align-items: center;
    gap: 10px;
    min-width: 0;
  }
  .accent-bar {
    width: 4px;
    height: 18px;
    border-radius: 2px;
    background: var(--blue);
    flex: none;
  }
  .accent-bar.green { background: var(--green); }
  .card-title {
    font-size: 15px;
    font-weight: 750;
    color: var(--ink);
    letter-spacing: -0.2px;
  }
  .card-subtitle {
    font-size: 12px;
    font-weight: 600;
    color: var(--blue);
    white-space: nowrap;
  }
  .badge {
    font-size: 11.5px;
    font-weight: 700;
    padding: 4px 10px;
    border-radius: 999px;
    background: var(--blue-soft);
    color: var(--blue);
    border: 1px solid #bfd8fc;
    white-space: nowrap;
  }
  .badge.green { background: var(--green-soft); color: var(--green); border-color: #aee6d4; }
  .badge.red { background: var(--red-soft); color: var(--red); border-color: #fecdd3; }

  .arena-wrap {
    position: relative;
    border-radius: 12px;
    overflow: hidden;
    border: 1px solid #cfe0f6;
    background: #ffffff;
    cursor: grab;
  }
  .arena-wrap:active { cursor: grabbing; }
  canvas { width: 100%; display: block; }
  .arena-hud {
    position: absolute;
    top: 12px;
    left: 12px;
    right: 12px;
    display: flex;
    justify-content: space-between;
    align-items: flex-start;
    pointer-events: none;
    gap: 8px;
    flex-wrap: wrap;
  }
  .hud-pills { display: flex; gap: 6px; flex-wrap: wrap; }
  .hud-pill {
    background: rgba(255, 255, 255, 0.90);
    backdrop-filter: blur(6px);
    border: 1px solid var(--line);
    border-radius: 8px;
    padding: 4px 10px;
    font-size: 11.5px;
    font-weight: 700;
    color: var(--ink);
    box-shadow: 0 2px 8px rgba(9, 38, 78, 0.06);
  }
  .hud-pill span { color: var(--blue); }
  .hud-pill.green span { color: var(--green); }
  .hud-hint {
    background: rgba(255, 255, 255, 0.84);
    border: 1px solid var(--line-soft);
    border-radius: 7px;
    padding: 3px 8px;
    font-size: 11px;
    color: var(--muted);
  }

  .legend-row {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 12px;
    flex-wrap: wrap;
    font-size: 12px;
    color: var(--muted);
  }
  .legend-items { display: flex; gap: 16px; flex-wrap: wrap; align-items: center; }
  .legend-items b { color: var(--ink); font-weight: 650; }
  .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 6px; vertical-align: middle; }

  .transport {
    display: flex;
    align-items: center;
    gap: 10px;
    background: var(--blue-tint);
    border: 1px solid var(--line);
    border-radius: 11px;
    padding: 8px 12px;
  }
  .btn {
    background: var(--surface);
    color: var(--ink);
    border: 1px solid var(--line);
    border-radius: 8px;
    padding: 6px 12px;
    font-family: inherit;
    font-size: 12.5px;
    font-weight: 700;
    cursor: pointer;
    transition: all 0.14s;
    white-space: nowrap;
  }
  .btn:hover { border-color: var(--blue); color: var(--blue); background: var(--blue-soft); }
  .btn.primary {
    background: var(--blue);
    border-color: var(--blue);
    color: #ffffff;
    box-shadow: 0 2px 8px rgba(7, 92, 214, 0.24);
  }
  .btn.primary:hover { background: #054db5; border-color: #054db5; color: #ffffff; }
  .btn.speed-btn.on { background: var(--ink); border-color: var(--ink); color: #fff; }
  .speed-group { display: flex; gap: 4px; }
  .scrubber {
    flex: 1;
    display: flex;
    align-items: center;
    gap: 10px;
    font-size: 12px;
    font-weight: 700;
    color: var(--muted);
    min-width: 140px;
  }
  input[type="range"] { flex: 1; accent-color: var(--blue); cursor: pointer; }

  /* Right column: BreakPoint giant metric comparison + scopes */
  .right-col { display: flex; flex-direction: column; gap: 14px; }

  .hero-compare {
    background: var(--surface);
    border: 1px solid var(--line);
    border-radius: 16px;
    padding: 16px 20px;
    box-shadow: var(--shadow);
    display: flex;
    flex-direction: column;
    gap: 12px;
  }
  .compare-top {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
  }
  .compare-kicker {
    display: flex;
    align-items: center;
    gap: 8px;
    font-size: 12.5px;
    font-weight: 700;
    color: var(--blue);
  }
  .compare-pair {
    display: grid;
    grid-template-columns: 1fr auto 1fr;
    align-items: center;
    gap: 12px;
    padding: 10px 14px;
    border-radius: 12px;
    background: var(--blue-tint);
    border: 1px solid #d7e7fb;
  }
  .metric-box .mlbl { font-size: 11.5px; font-weight: 600; color: var(--muted); }
  .metric-box .mval {
    font-size: 27px;
    font-weight: 800;
    letter-spacing: -0.6px;
    line-height: 1.15;
    margin-top: 3px;
  }
  .metric-box.before .mval { color: var(--red); }
  .metric-box.after .mval { color: var(--green); }
  .metric-box.after { text-align: right; }
  .compare-arrow {
    width: 34px;
    height: 34px;
    border-radius: 50%;
    background: var(--surface);
    border: 1.5px solid var(--blue);
    display: grid;
    place-items: center;
    color: var(--blue);
    font-weight: 800;
    font-size: 16px;
  }
  .sub-kpis {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 10px;
  }
  .sub-kpi {
    display: flex;
    justify-content: space-between;
    align-items: baseline;
    padding: 8px 12px;
    border-radius: 10px;
    border: 1px solid var(--line-soft);
    background: #fafcff;
    font-size: 12px;
    color: var(--muted);
  }
  .sub-kpi b { font-size: 14.5px; font-weight: 800; color: var(--ink); }
  .sub-kpi b.blue { color: var(--blue); }
  .sub-kpi b.amber { color: var(--amber); }

  .heat-wrap {
    display: grid;
    grid-template-columns: 176px 1fr;
    gap: 12px;
    align-items: center;
  }
  @media (max-width: 560px) { .heat-wrap { grid-template-columns: 1fr; } }
  .scope-canvas {
    border-radius: 10px;
    border: 1px solid var(--line-soft);
    background: #ffffff;
  }
  .mini-legend {
    display: flex;
    justify-content: space-between;
    gap: 10px;
    font-size: 11.5px;
    color: var(--muted);
    flex-wrap: wrap;
  }
  .mini-legend > div { display: flex; gap: 14px; flex-wrap: wrap; }

  /* Bottom BreakPoint hairline audit ledger */
  .audit-grid {
    display: grid;
    grid-template-columns: 1.55fr 1fr;
    gap: 16px;
  }
  @media (max-width: 1120px) { .audit-grid { grid-template-columns: 1fr; } }
  table {
    width: 100%;
    border-collapse: collapse;
    font-size: 12.5px;
  }
  th, td {
    text-align: left;
    padding: 9px 10px;
    border-bottom: 1px solid var(--line-soft);
  }
  th {
    font-size: 11.5px;
    color: var(--muted);
    background: var(--blue-tint);
    font-weight: 700;
  }
  tbody tr { transition: background 0.14s; }
  tbody tr.clickable { cursor: pointer; }
  tbody tr.clickable:hover, tbody tr.selected { background: #f2f7ff; }
  td.num, th.num { text-align: right; }
  .pill {
    display: inline-block;
    padding: 2px 8px;
    border-radius: 6px;
    font-size: 11px;
    font-weight: 700;
  }
  .pill.pass { background: var(--green-soft); color: var(--green); }
  .pill.fail { background: var(--red-soft); color: var(--red); }
  .pill.cloud { background: var(--blue-soft); color: var(--blue); }

  .llm-detail {
    background: var(--blue-tint);
    border: 1px solid #cfe0f8;
    border-radius: 10px;
    padding: 10px 14px;
    font-size: 12px;
    line-height: 1.55;
    color: var(--ink-soft);
  }
  .llm-detail-hdr {
    display: flex;
    justify-content: space-between;
    flex-wrap: wrap;
    gap: 8px;
    margin-bottom: 4px;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 11px;
    color: var(--blue);
    font-weight: 700;
  }

  .gate-strip {
    display: flex;
    gap: 8px;
    flex-wrap: wrap;
    margin-top: 2px;
  }
  .gate-chip {
    font-size: 11.5px;
    font-weight: 600;
    padding: 4px 10px;
    border-radius: 8px;
    background: var(--red-soft);
    color: var(--red);
    border: 1px solid #fecdd3;
  }

  footer {
    max-width: 1560px;
    width: 100%;
    margin: 0 auto;
    padding: 4px 28px 22px;
    display: flex;
    justify-content: space-between;
    flex-wrap: wrap;
    gap: 8px;
    font-size: 12px;
    color: var(--muted);
  }

  /* Clean frame-capture embed mode used during BreakPoint-style video recording */
  body.embed-mode { background: #ffffff; background-image: none; overflow: hidden; }
  body.embed-mode header,
  body.embed-mode .stage-rail,
  body.embed-mode .audit-grid,
  body.embed-mode footer,
  body.embed-mode .transport,
  body.embed-mode #resetCamBtn,
  body.embed-mode .hud-hint { display: none !important; }
  body.embed-mode .page { max-width: 100%; padding: 8px 10px; gap: 10px; }
  body.embed-mode .main-grid { grid-template-columns: 1.56fr 1fr; gap: 14px; align-items: stretch; }
  body.embed-mode .card, body.embed-mode .hero-compare { box-shadow: none; border-color: #c5d9f3; padding: 12px 15px; gap: 9px; }
  body.embed-mode .card-hdr { padding-bottom: 8px; }
  body.embed-mode .right-col { gap: 10px; }
  body.embed-mode .compare-pair { padding: 8px 12px; }
  body.embed-mode .metric-box .mval { font-size: 24px; }
  body.embed-mode .heat-wrap { grid-template-columns: 148px 1fr; }
  body.embed-mode #wallHeat { width: 148px; height: 148px; }
  body.embed-mode #windScope { height: 148px; }
  body.embed-mode #forceScope { height: 138px; }
  body.embed-mode #arena3d { height: 590px; }
</style>
</head>
<body>
<header>
  <div class="masthead">
    <div class="brand-group">
      <div class="logo-bars" aria-hidden="true"><i></i><i></i><i></i></div>
      <div class="brand-name">GustBreak</div>
      <div class="brand-sep"></div>
      <div class="brand-sub">MathWorks Global Student Challenge 2026 &nbsp;/&nbsp; Drones</div>
    </div>
    <nav class="scenario-tabs" id="scenarioTabs" aria-label="Replay Scenarios"></nav>
  </div>
</header>

<div class="page">
  <section class="stage-rail" id="stageRail" aria-label="Closed-loop engineering pipeline">
    <div class="stage-node" data-stage="0"><span class="stage-dot"></span><div class="stage-meta"><span class="stage-kicker">01 · SIMULINK TWIN</span><span class="stage-title">8×8 Staggered Wind-Wall</span></div></div>
    <div class="stage-node" data-stage="1"><span class="stage-dot"></span><div class="stage-meta"><span class="stage-kicker">02 · NOISY SENSORS</span><span class="stage-title">120 Hz Quaternion EKF</span></div></div>
    <div class="stage-node" data-stage="2"><span class="stage-dot"></span><div class="stage-meta"><span class="stage-kicker">03 · NONLINEAR LAW</span><span class="stage-title">Geo SE(3) + Dual LESO</span></div></div>
    <div class="stage-node" data-stage="3"><span class="stage-dot"></span><div class="stage-meta"><span class="stage-kicker">04 · LIVE CLOUD AI</span><span class="stage-title">DeepSeek Red / Blue Loop</span></div></div>
    <div class="stage-node" data-stage="4"><span class="stage-dot"></span><div class="stage-meta"><span class="stage-kicker">05 · DEPLOYABILITY</span><span class="stage-title">ISO C11 SIL · 0.09 µs</span></div></div>
  </section>

  <section class="main-grid">
    <article class="card">
      <div class="card-hdr">
        <div class="card-title-wrap">
          <span class="accent-bar"></span>
          <span class="card-title" id="arenaTitle">3D Wind-Wall Co-Simulation Arena</span>
        </div>
        <span class="badge" id="timeBadge">t = 0.00 s</span>
      </div>

      <div class="arena-wrap" id="arenaWrap">
        <canvas id="arena3d" width="960" height="540"></canvas>
        <div class="arena-hud">
          <div class="hud-pills">
            <div class="hud-pill">Pitot <span id="hudWind">0.0 m/s</span></div>
            <div class="hud-pill green">LESO F̂_x <span id="hudForce">0.0 mN</span></div>
            <div class="hud-pill">Sensor <span id="hudEkf">EKF ON</span></div>
          </div>
          <div class="hud-hint">Drag 3D view to orbit</div>
        </div>
      </div>

      <div class="legend-row">
        <div class="legend-items">
          <span><i class="dot" style="background:#c81e3a"></i><b id="legA">Baseline / Before Patch</b></span>
          <span><i class="dot" style="background:#02846b"></i><b id="legB">Geo-LESO / After Patch</b></span>
          <span><i class="dot" style="background:#075cd6"></i>8×8 Staggered Streamlines</span>
          <span><i class="dot" style="background:#b45309"></i>Target Reference</span>
        </div>
        <button class="btn" id="resetCamBtn" style="padding:4px 9px;font-size:11.5px;">Reset Angle</button>
      </div>

      <div class="transport">
        <button id="playBtn" class="btn primary" data-testid="play-btn">Pause</button>
        <button id="resetBtn" class="btn" data-testid="reset-btn">Replay</button>
        <div class="scrubber">
          <span>0.0 s</span>
          <input type="range" id="timeSlider" min="0" max="100" value="0" aria-label="Timeline scrubber">
          <span id="durLabel">8.0 s</span>
        </div>
        <div class="speed-group" id="speedGroup">
          <button class="btn speed-btn" data-speed="0.5">0.5×</button>
          <button class="btn speed-btn on" data-speed="1">1×</button>
          <button class="btn speed-btn" data-speed="1.5">1.5×</button>
        </div>
      </div>
    </article>

    <div class="right-col">
      <section class="hero-compare">
        <div class="compare-top">
          <div class="compare-kicker"><span class="accent-bar" style="height:14px;"></span>3D Position Tracking Comparison</div>
          <span class="badge green" id="gainPill">Verified Simulink</span>
        </div>
        <div class="compare-pair">
          <div class="metric-box before">
            <div class="mlbl" id="kpiALbl">Baseline / Before</div>
            <div class="mval" id="kpiAVal">--</div>
          </div>
          <div class="compare-arrow" aria-hidden="true">→</div>
          <div class="metric-box after">
            <div class="mlbl" id="kpiBLbl">Geo-LESO / After</div>
            <div class="mval" id="kpiBVal">--</div>
          </div>
        </div>
        <div class="sub-kpis">
          <div class="sub-kpi"><span>Wind-Wall Pitot</span><b class="blue" id="kpiWindVal">--</b></div>
          <div class="sub-kpi"><span>Gust Rise Speedup</span><b class="amber" id="kpiSpdVal">--</b></div>
        </div>
      </section>

      <article class="card">
        <div class="card-hdr">
          <div class="card-title-wrap">
            <span class="accent-bar"></span>
            <span class="card-title">8×8 Staggered Fan Wall &amp; Pitot Scope</span>
          </div>
          <span class="badge" id="pitotBadge">0.00 m/s</span>
        </div>
        <div class="heat-wrap">
          <canvas id="wallHeat" class="scope-canvas" width="176" height="176"></canvas>
          <canvas id="windScope" class="scope-canvas" width="356" height="176"></canvas>
        </div>
        <div class="mini-legend">
          <div>
            <span><i class="dot" style="background:#075cd6"></i>Staggered 2×2 Pitot</span>
            <span><i class="dot" style="background:#b45309"></i>Synchronous 1×1 Baseline</span>
          </div>
          <span>2×2 Supercell P1–P4</span>
        </div>
      </article>

      <article class="card">
        <div class="card-hdr">
          <div class="card-title-wrap">
            <span class="accent-bar green"></span>
            <span class="card-title">Dual-LESO Wind-Force Identification</span>
          </div>
          <span class="badge green" id="forceBadge">0.0 mN</span>
        </div>
        <canvas id="forceScope" class="scope-canvas" width="544" height="164"></canvas>
        <div class="mini-legend">
          <div>
            <span><i class="dot" style="background:#09264e"></i>True Aero Force F_x</span>
            <span><i class="dot" style="background:#02846b"></i>LESO Estimate F̂_x</span>
          </div>
          <span id="forceErrLbl">|ΔF_x| = 0.0 mN</span>
        </div>
      </article>
    </div>
  </section>

  <section class="audit-grid">
    <article class="card">
      <div class="card-hdr">
        <div class="card-title-wrap">
          <span class="accent-bar"></span>
          <span class="card-title">Live Cloud GenAI Red-Team / Blue-Team Chaos Immunity Ledger</span>
        </div>
        <span class="badge" id="llmBadge">deepseek-v4.1-flash-1214 · high</span>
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
              <th>Cloud Gateway</th>
            </tr>
          </thead>
          <tbody></tbody>
        </table>
      </div>
      <div class="llm-detail" id="llmDetail"></div>
      <div class="gate-strip" id="gateStrip"></div>
    </article>

    <article class="card">
      <div class="card-hdr">
        <div class="card-title-wrap">
          <span class="accent-bar green"></span>
          <span class="card-title">Compiled ISO C11 Embedded SIL Parity</span>
        </div>
        <span class="badge green">clang -std=c11 -O2 -ffp-contract=off</span>
      </div>
      <div style="overflow-x:auto">
        <table id="silTable">
          <thead>
            <tr>
              <th>SIL Case</th>
              <th class="num">RMSE</th>
              <th class="num">Max ΔRPM</th>
              <th class="num">Mean (ns)</th>
            </tr>
          </thead>
          <tbody></tbody>
        </table>
      </div>
      <div class="llm-detail" id="silFootNote" style="margin-top:auto;">
        <div class="llm-detail-hdr"><span>ZERO-ALLOCATION FLOAT32 FIRMWARE</span><span>120 Hz BUDGET: 8,333 µs</span></div>
        Loading verified C11 SIL parity &amp; Monte Carlo metrics...
      </div>
    </article>
  </section>
</div>

<footer>
  <span><b>GustBreak</b> · Zero-Extra-Toolbox MATLAB &amp; Simulink R2026b · 100% Synthetic Open-Source Physics</span>
  <span>Self-Contained Offline HTML5 Replay Cockpit · Click Any Red/Blue Row to Inspect Cloud Rationale</span>
</footer>

<script>
const REPLAY_DATA = __REPLAY_JSON_PLACEHOLDER__;
const TRACE_DATA  = __TRACE_JSON_PLACEHOLDER__;
const HALL_DATA   = __HALL_JSON_PLACEHOLDER__;

const TAB_META = {
  w2_fast_front:   { num: "01", short: "W2 Fast-Front",  stage: 0, ekf: "Truth / 120 Hz" },
  w6_inverted_ekf: { num: "02", short: "W6 168° + EKF",  stage: 1, ekf: "120 Hz Noisy EKF" },
  r3_redblue_tello:{ num: "03", short: "R3 GenAI Tello", stage: 3, ekf: "Live DeepSeek + EKF" },
  w7_agile_fig8:   { num: "04", short: "W7 Agile Fig-8", stage: 2, ekf: "120 Hz Noisy EKF" }
};

const scKeys = Object.keys(REPLAY_DATA.scenarios);
const tabsEl = document.getElementById("scenarioTabs");

let curKey = scKeys[0];
let frameIdx = 0;
let playing = true;
let speed = 1.0;
let lastTs = performance.now();
let userYaw = 0.0;
let userPitch = 0.0;
let selectedRound = 2; // Default highlight Round 3 (168-deg breakthrough)

// Build BreakPoint-style top scenario tabs
function buildTabs() {
  tabsEl.innerHTML = "";
  scKeys.forEach((k, idx) => {
    const meta = TAB_META[k] || { num: String(idx + 1).padStart(2, "0"), short: k };
    const btn = document.createElement("button");
    btn.className = "sc-tab" + (k === curKey ? " active" : "");
    btn.dataset.key = k;
    btn.innerHTML = `<span class="num">${meta.num}</span><span>${meta.short}</span>`;
    btn.addEventListener("click", () => selectScenario(k));
    tabsEl.appendChild(btn);
  });
}

function selectScenario(k) {
  if (!REPLAY_DATA.scenarios[k]) return;
  curKey = k;
  frameIdx = 0;
  document.querySelectorAll(".sc-tab").forEach(el => el.classList.toggle("active", el.dataset.key === k));
  const stg = (TAB_META[k] || {}).stage ?? 0;
  document.querySelectorAll(".stage-node").forEach(el => el.classList.toggle("active", Number(el.dataset.stage) === stg));
  render();
}

// Populate GenAI Red/Blue + Anti-Hallucination Gate + ISO C11 SIL ledgers
function showRoundDetail(idx) {
  selectedRound = idx;
  document.querySelectorAll("#rbTable tbody tr").forEach((tr, i) => tr.classList.toggle("selected", i === idx));
  const tr = TRACE_DATA[idx];
  const box = document.getElementById("llmDetail");
  if (!tr) { box.style.display = "none"; return; }
  const ra = tr.red_llm_audit || {};
  const ba = tr.blue_llm_audit || {};
  const totTok = (ra.total_tokens || 0) + (ba.total_tokens || 0);
  box.innerHTML = `
    <div class="llm-detail-hdr">
      <span>${tr.attack_id} → ${tr.patch_id} · ${(ba.model || tr.llm_model || "deepseek-v4.1-flash-1214")} (${ba.reasoning_effort || tr.reasoning_effort || "high"})</span>
      <span>Req: ${(ba.request_id || "offline").slice(0, 14)}… · ${totTok.toLocaleString()} tok</span>
    </div>
    <div><b>Blue-Team Rationale:</b> ${tr.patch_rationale || (tr.patch && tr.patch.rationale) || ""}</div>`;
}

(function populateAudits() {
  const rbRows = Array.isArray(REPLAY_DATA.redblue_summary) ? REPLAY_DATA.redblue_summary : [];
  const rbBody = document.querySelector("#rbTable tbody");
  if (rbRows.length) {
    const firstModel = rbRows[0].llm_model || "deepseek-v4.1-flash-1214";
    const firstEff = rbRows[0].reasoning_effort ? ` · ${rbRows[0].reasoning_effort}` : "";
    document.getElementById("llmBadge").textContent = `${firstModel}${firstEff}`;
    rbBody.innerHTML = rbRows.map((r, i) => {
      const cfBef = r.cf_before_survived ? `${Number(r.cf_before_rmse_cm).toFixed(2)} cm` : `<span class="pill fail">CRASH</span>`;
      const cfAft = r.cf_after_survived ? `<span class="pill pass">${Number(r.cf_after_rmse_cm).toFixed(2)} cm</span>` : `<span class="pill fail">CRASH</span>`;
      const tlAft = r.tl_after_survived ? `<span class="pill pass">${Number(r.tl_after_rmse_cm).toFixed(2)} cm</span>` : `<span class="pill fail">CRASH</span>`;
      const modeLbl = r.gateway_mode === "live_llm_api" ? "Live Cloud API" : "Offline Replay";
      return `<tr class="clickable" data-idx="${i}">
        <td><b>${r.attack_id}</b></td>
        <td>${r.patch_id}</td>
        <td class="num">${cfBef}</td>
        <td class="num">${cfAft}</td>
        <td class="num">${tlAft}</td>
        <td class="num"><b>${Number(r.mission_preservation_score).toFixed(3)}</b></td>
        <td><span class="pill cloud">${modeLbl}</span></td>
      </tr>`;
    }).join("");
    rbBody.querySelectorAll("tr").forEach(tr => tr.addEventListener("click", () => showRoundDetail(Number(tr.dataset.idx))));
    showRoundDetail(Math.min(selectedRound, rbRows.length - 1));
  }

  const gateStrip = document.getElementById("gateStrip");
  if (Array.isArray(HALL_DATA) && HALL_DATA.length) {
    gateStrip.innerHTML = HALL_DATA.map(h => {
      const nV = Array.isArray(h.violations) ? h.violations.length : 1;
      return `<span class="gate-chip">Gate Blocked ${h.id} (${nV} physical violations)</span>`;
    }).join("");
  }

  const silRows = Array.isArray(REPLAY_DATA.sil_summary) ? REPLAY_DATA.sil_summary : [];
  const silBody = document.querySelector("#silTable tbody");
  if (silRows.length) {
    silBody.innerHTML = silRows.map(s => `<tr>
      <td><b>${s.case_tag || s.case_name || s.drone}</b></td>
      <td class="num">${Number(s.sim_rmse_cm).toFixed(2)} cm</td>
      <td class="num">${Number(s.max_rpm_err).toFixed(4)}</td>
      <td class="num"><span class="pill pass">${(Number(s.mean_tick_us) * 1000).toFixed(1)} ns</span></td>
    </tr>`).join("");

    const cfMaxRpm = Math.max(...silRows.filter(s => String(s.drone) === "cf2x").map(s => Number(s.max_rpm_err)));
    const allMaxRpm = Math.max(...silRows.map(s => Number(s.max_rpm_err)));
    const meanNs = (silRows.reduce((acc, s) => acc + Number(s.mean_tick_us), 0) / silRows.length) * 1000;
    const p99Ns  = Math.max(...silRows.map(s => Number(s.p99_tick_us))) * 1000;
    const ramB   = Number(silRows[0].state_bytes || 108) + Number(silRows[0].params_bytes || 292);
    const mc = REPLAY_DATA.monte_carlo_summary;
    const mcLine = mc
      ? `<br><b>Monte Carlo (&plusmn;15% m/J, &plusmn;20% &tau;<sub>m</sub>):</b> ${mc.n_survived}/${mc.n_trials} survived (${Number(mc.survival_pct).toFixed(0)}%), median ${Number(mc.rmse_median_cm).toFixed(2)} cm, ${mc.gate_ab ? `${mc.gate_ab.gate_on_rejected} UWB NLOS ticks blocked` : "ES-EKF 3&sigma; verified"}.`
      : "";
    const fnEl = document.getElementById("silFootNote");
    if (fnEl) {
      fnEl.innerHTML = `
        <div class="llm-detail-hdr"><span>ZERO-HEAP FLOAT32 · ${ramB} B STATIC RAM</span><span>120 Hz BUDGET: 8,333 µs</span></div>
        Exact pole-placement LADRC/LESO matches Simulink within <b>${cfMaxRpm.toFixed(4)} RPM</b> on CF2X (<b>${allMaxRpm.toFixed(3)} RPM</b> worst across all 4 suites, &lt;0.0006%) at <b>${meanNs.toFixed(1)} ns mean / ${p99Ns.toFixed(1)} ns P99</b> (0.0007% CPU budget).${mcLine}`;
    }
  }
})();

// Setup HiDPI 2x canvas backing resolution for razor-sharp rendering & video capture
function setupHiDPI(canvas, cssW, cssH) {
  const dpr = Math.min(2, window.devicePixelRatio || 2);
  canvas.width = cssW * dpr;
  canvas.height = cssH * dpr;
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w: cssW, h: cssH };
}

const c3d = document.getElementById("arena3d");
const g3 = setupHiDPI(c3d, 960, 540);
const gH = setupHiDPI(document.getElementById("wallHeat"), 176, 176);
const gW = setupHiDPI(document.getElementById("windScope"), 356, 176);
const gF = setupHiDPI(document.getElementById("forceScope"), 544, 164);
const slider = document.getElementById("timeSlider");

// Interactive 3D mouse orbit
let dragging = false, dragX = 0, dragY = 0;
const wrap3d = document.getElementById("arenaWrap");
wrap3d.addEventListener("pointerdown", e => { dragging = true; dragX = e.clientX; dragY = e.clientY; wrap3d.setPointerCapture(e.pointerId); });
wrap3d.addEventListener("pointermove", e => {
  if (!dragging) return;
  userYaw += (e.clientX - dragX) * 0.007;
  userPitch = Math.max(-0.22, Math.min(0.35, userPitch + (e.clientY - dragY) * 0.005));
  dragX = e.clientX; dragY = e.clientY;
  render();
});
wrap3d.addEventListener("pointerup", () => { dragging = false; });
document.getElementById("resetCamBtn").addEventListener("click", () => { userYaw = 0; userPitch = 0; render(); });

function qToR(q) {
  let n = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  const w = q[0]/n, x = q[1]/n, y = q[2]/n, z = q[3]/n;
  return [
    [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y)],
    [2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x)],
    [2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)]
  ];
}

function project(x, y, z, yawCam, pitchCam) {
  const ca = Math.cos(yawCam), sa = Math.sin(yawCam);
  const xr =  ca * x + sa * y;
  const yr = -sa * x + ca * y;
  const cp = Math.cos(pitchCam), sp = Math.sin(pitchCam);
  const yp = yr * cp - (z - 0.92) * sp;
  const zp = yr * sp + (z - 0.92) * cp;
  const scale = 540 / (3.85 - yp * 0.56);
  return [g3.w * 0.535 + xr * scale, g3.h * 0.595 - zp * scale, scale];
}

// BreakPoint pure-white to royal-cobalt aerodynamic velocity ramp
function heatColor(norm) {
  const v = Math.max(0, Math.min(1, norm));
  const r = Math.round(236 - 224 * Math.pow(v, 0.85));
  const g = Math.round(244 - 166 * Math.pow(v, 0.92));
  const b = Math.round(255 - 40 * Math.pow(v, 1.05));
  return `rgb(${r},${g},${b})`;
}

function shadeHex(hex, factor) {
  const n = parseInt(hex.slice(1), 16);
  const r = Math.max(0, Math.min(255, Math.round(((n >> 16) & 255) * factor)));
  const g = Math.max(0, Math.min(255, Math.round(((n >> 8) & 255) * factor)));
  const b = Math.max(0, Math.min(255, Math.round((n & 255) * factor)));
  return `rgb(${r},${g},${b})`;
}

// Project a world point and return [sx, sy, depth] (higher depth = closer to camera)
function project3(x, y, z, yawCam, pitchCam) {
  const ca = Math.cos(yawCam), sa = Math.sin(yawCam);
  const xr =  ca * x + sa * y;
  const yr = -sa * x + ca * y;
  const cp = Math.cos(pitchCam), sp = Math.sin(pitchCam);
  const yp = yr * cp - (z - 0.92) * sp;
  const zp = yr * sp + (z - 0.92) * cp;
  const scale = 540 / (3.85 - yp * 0.56);
  return [g3.w * 0.535 + xr * scale, g3.h * 0.595 - zp * scale, yp];
}

function drawQuad(ctx, pos, quat, color, tagLabel, yawCam, pitchCam, tNow, labelSide = -1) {
  const R = qToR(quat);
  const zClamped = Math.max(0.03, pos[2]);
  const crashed = pos[2] <= 0.05;
  const cx = pos[0], cy = pos[1], cz = zClamped;
  const S = 1.72; // Generous CAD visual scale for unmistakable solid-body detail in 1080p video

  // Transform body-frame (FLU) point -> world -> screen + depth
  const toW = (bx, by, bz) => [
    cx + S * (R[0][0]*bx + R[0][1]*by + R[0][2]*bz),
    cy + S * (R[1][0]*bx + R[1][1]*by + R[1][2]*bz),
    Math.max(0.015, cz + S * (R[2][0]*bx + R[2][1]*by + R[2][2]*bz))
  ];
  const toS = (bx, by, bz) => {
    const w = toW(bx, by, bz);
    return project3(w[0], w[1], w[2], yawCam, pitchCam);
  };
  const rotN = (nx, ny, nz) => [
    R[0][0]*nx + R[0][1]*ny + R[0][2]*nz,
    R[1][0]*nx + R[1][1]*ny + R[1][2]*nz,
    R[2][0]*nx + R[2][1]*ny + R[2][2]*nz
  ];
  // Directional key-light in world frame (top-front-left)
  const lightDot = (n) => Math.max(0.45, Math.min(1.18, 0.72 + 0.32 * n[2] + 0.16 * n[0] - 0.10 * n[1]));

  // Ground shadow & dashed altitude drop line
  const sh = project3(cx, cy, 0.0, yawCam, pitchCam);
  const hub = toS(0, 0, 0);
  ctx.save();
  ctx.strokeStyle = color;
  ctx.globalAlpha = 0.28;
  ctx.lineWidth = 1.3;
  ctx.setLineDash([4, 4]);
  ctx.beginPath(); ctx.moveTo(hub[0], hub[1]); ctx.lineTo(sh[0], sh[1]); ctx.stroke();
  ctx.setLineDash([]);
  ctx.fillStyle = color;
  ctx.globalAlpha = 0.13;
  ctx.beginPath(); ctx.ellipse(sh[0], sh[1], 24, 9.5, 0, 0, Math.PI * 2); ctx.fill();
  ctx.restore();

  // Painter's-algorithm primitive queue for true 3D occlusion even at 168° inverted tumble
  const prims = [];
  const addPoly = (ptsB, baseHex, strokeHex, lineW = 0.85, alpha = 1.0, normalB = [0, 0, 1]) => {
    const sp = ptsB.map(p => toS(p[0], p[1], p[2]));
    const depth = sp.reduce((acc, p) => acc + p[2], 0) / sp.length;
    const nw = rotN(normalB[0], normalB[1], normalB[2]);
    const fill = shadeHex(baseHex, lightDot(nw));
    prims.push({ depth, draw: () => {
      ctx.save();
      ctx.globalAlpha = alpha;
      ctx.beginPath();
      sp.forEach((p, idx) => idx === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1]));
      ctx.closePath();
      ctx.fillStyle = fill;
      ctx.fill();
      if (strokeHex) { ctx.strokeStyle = strokeHex; ctx.lineWidth = lineW; ctx.lineJoin = "round"; ctx.stroke(); }
      ctx.restore();
    }});
  };

  // Helper: 3D solid extruded prism from a 2D polygon in body XY between z0 and z1
  const addExtrudedPoly = (ringXY, z0, z1, topHex, sideHex, botHex, strokeHex) => {
    const n = ringXY.length;
    addPoly(ringXY.map(([x, y]) => [x, y, z0]), botHex, strokeHex, 0.7, 1.0, [0, 0, -1]);
    addPoly(ringXY.map(([x, y]) => [x, y, z1]), topHex, strokeHex, 0.9, 1.0, [0, 0, 1]);
    for (let i = 0; i < n; i++) {
      const a = ringXY[i], b = ringXY[(i + 1) % n];
      const dx = b[0] - a[0], dy = b[1] - a[1];
      const len = Math.hypot(dx, dy) || 1;
      addPoly(
        [[a[0], a[1], z0], [b[0], b[1], z0], [b[0], b[1], z1], [a[0], a[1], z1]],
        sideHex, strokeHex, 0.65, 1.0, [dy / len, -dx / len, 0]
      );
    }
  };

  // Helper: 3D solid rectangular spar connecting (x0,y0) to (x1,y1) with width hw and height [z0, z1]
  const addBeam = (x0, y0, x1, y1, hw, z0, z1, topHex, sideHex, strokeHex) => {
    const dx = x1 - x0, dy = y1 - y0, len = Math.hypot(dx, dy) || 1;
    const px = -dy / len * hw, py = dx / len * hw;
    const ring = [[x0+px, y0+py], [x1+px, y1+py], [x1-px, y1-py], [x0-px, y0-py]];
    addExtrudedPoly(ring, z0, z1, topHex, sideHex, sideHex, strokeHex);
  };

  // Helper: 3D cylinder (brushless motor bell / hub)
  const addCylinder = (mx, my, rad, z0, z1, segs, topHex, sideHex, strokeHex) => {
    const ring = [];
    for (let i = 0; i < segs; i++) {
      const a = (i / segs) * Math.PI * 2;
      ring.push([mx + rad * Math.cos(a), my + rad * Math.sin(a)]);
    }
    addExtrudedPoly(ring, z0, z1, topHex, sideHex, sideHex, strokeHex);
  };

  const darkSlate = "#163158";
  const midSlate  = "#274775";
  const shellTop  = "#f6faff";
  const shellSide = "#cfe0f6";
  const accentHex = color;

  // 1. Underside landing skids (4 corner micro-feet + 2 side rails so inverted orientation is unmistakable)
  [-0.036, 0.036].forEach(sy => {
    addBeam(-0.044, sy, 0.044, sy, 0.005, -0.034, -0.026, midSlate, darkSlate, "#0d2240");
    [-0.026, 0.026].forEach(sx => {
      addBeam(sx - 0.004, sy, sx + 0.004, sy, 0.0045, -0.028, -0.006, midSlate, darkSlate, null);
    });
  });

  // 2. Central octagonal carbon/PCB lower deck
  const oct = [
    [0.058, 0.022], [0.026, 0.048], [-0.028, 0.048], [-0.056, 0.022],
    [-0.056, -0.022], [-0.028, -0.048], [0.026, -0.048], [0.058, -0.022]
  ];
  addExtrudedPoly(oct, -0.010, 0.004, midSlate, darkSlate, "#0c1d38", "#0b1e3a");

  // 3. Sculpted LiPo battery / avionics upper canopy + color-coded status dorsal fin
  const canopy = [
    [0.046, 0.016], [0.020, 0.032], [-0.024, 0.032], [-0.044, 0.016],
    [-0.044, -0.016], [-0.024, -0.032], [0.020, -0.032], [0.046, -0.016]
  ];
  addExtrudedPoly(canopy, 0.004, 0.026, shellTop, shellSide, midSlate, "#7a9cc7");
  // Color-coded top identification stripe running along +X axis
  addBeam(-0.034, 0, 0.034, 0, 0.009, 0.026, 0.030, accentHex, shadeHex(accentHex, 0.82), null);

  // 4. Front heading optical-camera visor (+x_B forward nose cone)
  addCylinder(0.054, 0, 0.012, 0.002, 0.018, 8, "#075cd6", "#0b3d91", "#ffffff");

  // 5. Four solid 3D tapered arms + brushless motor bells + shrouded prop guards + sculpted twin blades
  const armDist = 0.132;
  const motors = [
    [ armDist / Math.SQRT2, -armDist / Math.SQRT2,  1],
    [-armDist / Math.SQRT2, -armDist / Math.SQRT2, -1],
    [-armDist / Math.SQRT2,  armDist / Math.SQRT2,  1],
    [ armDist / Math.SQRT2,  armDist / Math.SQRT2, -1]
  ];

  motors.forEach(([mx, my, dir], idx) => {
    // Solid carbon arm beam + accent trim bar
    addBeam(0, 0, mx, my, 0.011, -0.008, 0.005, midSlate, darkSlate, "#0c1f3d");
    addBeam(mx * 0.25, my * 0.25, mx * 0.86, my * 0.86, 0.0045, 0.005, 0.008, accentHex, accentHex, null);

    // 3D cylindrical brushless motor housing + copper stator band + bright metallic bell cap
    addCylinder(mx, my, 0.017, -0.012, 0.011, 10, "#1c3b66", "#102849", "#0b1e3a");
    addCylinder(mx, my, 0.018, 0.011, 0.017, 10, "#d97706", "#b45309", null);
    addCylinder(mx, my, 0.015, 0.017, 0.025, 10, "#dbeafe", "#93b8e8", "#476381");

    // 3D Shrouded prop-guard duct ring (thin elevated collar around rotor)
    const rGuard = 0.068;
    const zProp = 0.027;
    const segs = 20;
    const guardPts = [];
    for (let s = 0; s <= segs; s++) {
      const a = (s / segs) * Math.PI * 2;
      guardPts.push(toS(mx + rGuard * Math.cos(a), my + rGuard * Math.sin(a), zProp));
    }
    const gDepth = guardPts.reduce((acc, p) => acc + p[2], 0) / guardPts.length;

    // Translucent swept rotor motion-blur disk + protective outer shroud ring + sculpted twin airfoil blades
    const spin = tNow * 22.0 * dir + idx * 1.3;
    const rBlade = 0.061;
    const bladePoly = (angOffset) => {
      const a = spin + angOffset;
      const ca = Math.cos(a), sa = Math.sin(a);
      const px = -sa, py = ca;
      return [
        toS(mx + 0.006*px, my + 0.006*py, zProp + 0.002),
        toS(mx + rBlade*0.52*ca + 0.011*px, my + rBlade*0.52*sa + 0.011*py, zProp + 0.004),
        toS(mx + rBlade*ca + 0.005*px, my + rBlade*sa + 0.005*py, zProp + 0.002),
        toS(mx + rBlade*ca - 0.005*px, my + rBlade*sa - 0.005*py, zProp + 0.002),
        toS(mx + rBlade*0.52*ca - 0.007*px, my + rBlade*0.52*sa - 0.007*py, zProp + 0.002),
        toS(mx - 0.006*px, my - 0.006*py, zProp + 0.002)
      ];
    };
    const b1 = bladePoly(0);
    const b2 = bladePoly(Math.PI);
    const spinner = toS(mx, my, zProp + 0.005);

    prims.push({ depth: gDepth - 0.015, draw: () => {
      ctx.save();
      // Swept translucent rotor disk
      ctx.beginPath();
      guardPts.forEach((p, i) => i === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1]));
      ctx.closePath();
      ctx.fillStyle = color;
      ctx.globalAlpha = 0.11;
      ctx.fill();
      // Shroud ring outer rim
      ctx.globalAlpha = 0.72;
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.9;
      ctx.stroke();

      // Solid sculpted 2-blade propeller
      ctx.globalAlpha = 0.88;
      [b1, b2].forEach(bp => {
        ctx.beginPath();
        bp.forEach((p, i) => i === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1]));
        ctx.closePath();
        ctx.fillStyle = idx < 2 ? "#09264e" : "#1e4072";
        ctx.fill();
        ctx.strokeStyle = "#ffffff";
        ctx.lineWidth = 0.6;
        ctx.stroke();
      });

      // Bright metallic prop spinner nut
      ctx.globalAlpha = 1.0;
      ctx.fillStyle = "#ffffff";
      ctx.beginPath(); ctx.arc(spinner[0], spinner[1], 2.8, 0, Math.PI * 2); ctx.fill();
      ctx.strokeStyle = "#09264e"; ctx.lineWidth = 1.0; ctx.stroke();
      ctx.restore();
    }});
  });

  // Sort all 3D CAD primitives back-to-front (more negative yp is closer to elevated camera)
  prims.sort((a, b) => b.depth - a.depth);
  prims.forEach(pr => pr.draw());

  // Collective thrust vector (+b3)
  const pBase = toS(0, 0, 0.032);
  const pTip  = toS(0, 0, 0.165);
  ctx.save();
  ctx.strokeStyle = "#075cd6";
  ctx.lineWidth = 2.4;
  ctx.lineCap = "round";
  ctx.beginPath(); ctx.moveTo(pBase[0], pBase[1]); ctx.lineTo(pTip[0], pTip[1]); ctx.stroke();
  const angT = Math.atan2(pTip[1] - pBase[1], pTip[0] - pBase[0]);
  ctx.beginPath();
  ctx.moveTo(pTip[0], pTip[1]);
  ctx.lineTo(pTip[0] - 8*Math.cos(angT - 0.5), pTip[1] - 8*Math.sin(angT - 0.5));
  ctx.moveTo(pTip[0], pTip[1]);
  ctx.lineTo(pTip[0] - 8*Math.cos(angT + 0.5), pTip[1] - 8*Math.sin(angT + 0.5));
  ctx.stroke();
  ctx.restore();

  // Crisp BreakPoint floating callout tag beside drone (staggered vertically so twin drones never collide)
  const badgeText = crashed ? `${tagLabel} · CRASH` : `${tagLabel} · z=${pos[2].toFixed(2)}m`;
  ctx.font = "700 11px -apple-system, BlinkMacSystemFont, sans-serif";
  const tw = ctx.measureText(badgeText).width + 14;
  const bx = Math.min(g3.w - tw - 10, Math.max(10, hub[0] + 32));
  const yOff = labelSide < 0 ? -40 : 16;
  const by = Math.min(g3.h - 28, Math.max(46, hub[1] + yOff));
  ctx.save();
  ctx.fillStyle = "rgba(255,255,255,0.94)";
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.roundRect(bx, by, tw, 22, 6); ctx.fill(); ctx.stroke();
  ctx.fillStyle = color;
  ctx.fillText(badgeText, bx + 7, by + 14.5);
  ctx.restore();
}

function renderScope(gObj, tArr, seriesList, yMin, yMax, curIdx, unitLabel) {
  const { ctx, w, h } = gObj;
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = "#ffffff"; ctx.fillRect(0, 0, w, h);
  const padL = 40, padR = 12, padT = 14, padB = 22;
  const pw = w - padL - padR, ph = h - padT - padB;

  ctx.strokeStyle = "#e6effa"; ctx.lineWidth = 1;
  ctx.fillStyle = "#5c7696"; ctx.font = "600 10px ui-monospace, Menlo, monospace";
  for (let i = 0; i <= 4; i++) {
    const gy = padT + (ph * i) / 4;
    ctx.beginPath(); ctx.moveTo(padL, gy); ctx.lineTo(w - padR, gy); ctx.stroke();
    const yVal = yMax - ((yMax - yMin) * i) / 4;
    ctx.fillText(`${Math.round(yVal)}`, 5, gy + 3.5);
  }
  ctx.fillStyle = "#075cd6"; ctx.font = "700 10px -apple-system, sans-serif";
  ctx.fillText(unitLabel, padL + 5, padT + 9);

  const N = tArr.length;
  const xAt = i => padL + (i / Math.max(1, N - 1)) * pw;
  const yAt = val => padT + ph - ((val - yMin) / Math.max(1e-6, yMax - yMin)) * ph;

  // Faint full-horizon ghost curves
  seriesList.forEach(s => {
    ctx.save();
    ctx.globalAlpha = 0.20;
    ctx.strokeStyle = s.color;
    ctx.lineWidth = 1.4;
    ctx.setLineDash(s.dash || []);
    ctx.beginPath();
    for (let i = 0; i < N; i++) {
      const px = xAt(i), py = yAt(s.data[i]);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.restore();
  });

  // Vertical live playhead rule
  const curX = xAt(curIdx);
  ctx.save();
  ctx.strokeStyle = "rgba(7, 92, 214, 0.28)";
  ctx.lineWidth = 1.3;
  ctx.setLineDash([3, 3]);
  ctx.beginPath(); ctx.moveTo(curX, padT); ctx.lineTo(curX, padT + ph); ctx.stroke();
  ctx.restore();

  // Active live-traced curves + glowing end-dot
  seriesList.forEach(s => {
    ctx.strokeStyle = s.color;
    ctx.lineWidth = s.width || 2.3;
    ctx.setLineDash(s.dash || []);
    ctx.beginPath();
    for (let i = 0; i <= curIdx; i++) {
      const px = xAt(i), py = yAt(s.data[i]);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.setLineDash([]);
    const ex = curX, ey = yAt(s.data[curIdx]);
    ctx.fillStyle = s.color;
    ctx.beginPath(); ctx.arc(ex, ey, 3.8, 0, Math.PI * 2); ctx.fill();
    ctx.strokeStyle = "#ffffff"; ctx.lineWidth = 1.4; ctx.stroke();
  });

  // X time labels
  ctx.fillStyle = "#6b85a4"; ctx.font = "600 10px ui-monospace, Menlo, monospace";
  ctx.fillText("0s", padL, h - 5);
  ctx.fillText(`${(tArr[N-1]/2).toFixed(1)}s`, padL + pw*0.47, h - 5);
  ctx.fillText(`${tArr[N-1].toFixed(1)}s`, w - padR - 22, h - 5);
}

function render() {
  const sc = REPLAY_DATA.scenarios[curKey];
  const meta = TAB_META[curKey] || { ekf: "120 Hz" };
  const N = sc.t.length;
  const k = Math.min(N - 1, Math.max(0, Math.floor(frameIdx)));
  const tNow = sc.t[k];
  const uStag = sc.pitot_stag[k];
  const uSync = sc.pitot_sync[k];
  const yawCam = 0.56 + 0.10 * Math.sin(tNow * 0.35) + userYaw;
  const pitchCam = 0.34 + userPitch;

  document.getElementById("arenaTitle").textContent = sc.title;
  document.getElementById("timeBadge").textContent = `t = ${tNow.toFixed(2)} s`;
  document.getElementById("durLabel").textContent = `${sc.t[N-1].toFixed(1)} s`;
  document.getElementById("hudWind").textContent = `${uStag.toFixed(1)} m/s`;
  document.getElementById("hudForce").textContent = `${sc.f_hat_x[k].toFixed(1)} mN`;
  document.getElementById("hudEkf").textContent = meta.ekf;
  document.getElementById("legA").textContent = sc.label_a;
  document.getElementById("legB").textContent = sc.label_b;
  document.getElementById("kpiALbl").textContent = sc.label_a;
  document.getElementById("kpiBLbl").textContent = sc.label_b;
  document.getElementById("kpiAVal").textContent = sc.survived_a ? `${sc.rmse_a.toFixed(2)} cm` : "CRASH";
  document.getElementById("kpiBVal").textContent = sc.survived_b ? `${sc.rmse_b.toFixed(2)} cm` : "CRASH";
  if (!sc.survived_a && sc.survived_b) {
    document.getElementById("gainPill").textContent = "100% Recovery Cured";
  } else if (sc.rmse_a > 0 && sc.rmse_b > 0) {
    const pct = Math.max(0, (1 - sc.rmse_b / sc.rmse_a) * 100);
    document.getElementById("gainPill").textContent = `−${pct.toFixed(1)}% Error Reduction`;
  }
  document.getElementById("kpiWindVal").textContent = `${uStag.toFixed(1)} / ${uSync.toFixed(1)} m/s`;
  document.getElementById("kpiSpdVal").textContent = (sc.speedup_x && !isNaN(sc.speedup_x)) ? `${sc.speedup_x.toFixed(2)}× faster` : "Dynamic";
  document.getElementById("pitotBadge").textContent = `${uStag.toFixed(2)} m/s`;
  document.getElementById("forceBadge").textContent = `F̂_x = ${sc.f_hat_x[k].toFixed(1)} mN`;
  const fDiff = Math.abs(sc.f_wind_x[k] - sc.f_hat_x[k]);
  document.getElementById("forceErrLbl").textContent = `|ΔF_x| = ${fDiff.toFixed(1)} mN`;
  slider.max = N - 1;
  slider.value = k;

  // 1. Render crisp BreakPoint White-Blue 3D Arena
  const ctx = g3.ctx;
  ctx.clearRect(0, 0, g3.w, g3.h);
  const bgGrad = ctx.createLinearGradient(0, 0, 0, g3.h);
  bgGrad.addColorStop(0, "#f5f9ff");
  bgGrad.addColorStop(1, "#ffffff");
  ctx.fillStyle = bgGrad;
  ctx.fillRect(0, 0, g3.w, g3.h);

  // Subtle architectural dot grid inside 3D canvas
  ctx.fillStyle = "rgba(24, 112, 204, 0.08)";
  for (let gx = 32; gx < g3.w; gx += 32) {
    for (let gy = 32; gy < g3.h; gy += 32) ctx.fillRect(gx, gy, 1.5, 1.5);
  }

  // Ground plane fill + crisp coordinate grid z = 0
  const gC = [
    project(-1.2, -1.15, 0, yawCam, pitchCam), project(1.2, -1.15, 0, yawCam, pitchCam),
    project(1.2,  1.15, 0, yawCam, pitchCam),  project(-1.2, 1.15, 0, yawCam, pitchCam)
  ];
  ctx.fillStyle = "rgba(230, 241, 255, 0.52)";
  ctx.beginPath();
  ctx.moveTo(gC[0][0], gC[0][1]);
  for (let i = 1; i < 4; i++) ctx.lineTo(gC[i][0], gC[i][1]);
  ctx.closePath(); ctx.fill();
  ctx.strokeStyle = "#b8d2f4"; ctx.lineWidth = 1.4; ctx.stroke();

  ctx.strokeStyle = "#d3e3f8"; ctx.lineWidth = 1;
  for (let g = -1.2; g <= 1.21; g += 0.4) {
    let p1 = project(g, -1.15, 0, yawCam, pitchCam), p2 = project(g, 1.15, 0, yawCam, pitchCam);
    ctx.beginPath(); ctx.moveTo(p1[0], p1[1]); ctx.lineTo(p2[0], p2[1]); ctx.stroke();
  }
  for (let g = -1.0; g <= 1.01; g += 0.5) {
    let p1 = project(-1.2, g, 0, yawCam, pitchCam), p2 = project(1.2, g, 0, yawCam, pitchCam);
    ctx.beginPath(); ctx.moveTo(p1[0], p1[1]); ctx.lineTo(p2[0], p2[1]); ctx.stroke();
  }

  // Crisp 3D Extruded 8x8 Programmable Ducted-Fan Wind-Wall cabinet at x = -1.15 m
  const wBack = [
    project(-1.26, -1.04, 0.16, yawCam, pitchCam), project(-1.26, 1.04, 0.16, yawCam, pitchCam),
    project(-1.26,  1.04, 2.04, yawCam, pitchCam), project(-1.26, -1.04, 2.04, yawCam, pitchCam)
  ];
  const wFrame = [
    project(-1.15, -1.04, 0.16, yawCam, pitchCam), project(-1.15, 1.04, 0.16, yawCam, pitchCam),
    project(-1.15,  1.04, 2.04, yawCam, pitchCam), project(-1.15, -1.04, 2.04, yawCam, pitchCam)
  ];
  // Cabinet top & side thickness plates for solid 3D industrial feel
  ctx.fillStyle = "#dbeafe";
  ctx.beginPath();
  ctx.moveTo(wBack[3][0], wBack[3][1]); ctx.lineTo(wBack[2][0], wBack[2][1]);
  ctx.lineTo(wFrame[2][0], wFrame[2][1]); ctx.lineTo(wFrame[3][0], wFrame[3][1]); ctx.closePath();
  ctx.fill(); ctx.strokeStyle = "#5b8fd9"; ctx.lineWidth = 1.4; ctx.stroke();

  ctx.fillStyle = "#bfd6f6";
  ctx.beginPath();
  ctx.moveTo(wBack[0][0], wBack[0][1]); ctx.lineTo(wFrame[0][0], wFrame[0][1]);
  ctx.lineTo(wFrame[3][0], wFrame[3][1]); ctx.lineTo(wBack[3][0], wBack[3][1]); ctx.closePath();
  ctx.fill(); ctx.strokeStyle = "#5b8fd9"; ctx.lineWidth = 1.4; ctx.stroke();

  // Floor stand legs
  [-0.92, 0.92].forEach(ly => {
    const tL = project(-1.20, ly, 0.16, yawCam, pitchCam), bL = project(-1.20, ly, 0.0, yawCam, pitchCam);
    ctx.strokeStyle = "#163158"; ctx.lineWidth = 3.2;
    ctx.beginPath(); ctx.moveTo(tL[0], tL[1]); ctx.lineTo(bL[0], bL[1]); ctx.stroke();
  });

  ctx.fillStyle = "#ffffff";
  ctx.beginPath();
  ctx.moveTo(wFrame[0][0], wFrame[0][1]);
  for (let i = 1; i < 4; i++) ctx.lineTo(wFrame[i][0], wFrame[i][1]);
  ctx.closePath(); ctx.fill();
  ctx.strokeStyle = "#075cd6"; ctx.lineWidth = 2.2; ctx.stroke();

  for (let r = 0; r < 8; r++) {
    for (let c = 0; c < 8; c++) {
      const y0 = -0.98 + (c / 8) * 1.96, y1 = -0.98 + ((c+1) / 8) * 1.96;
      const z0 =  0.20 + (r / 8) * 1.80, z1 =  0.20 + ((r+1) / 8) * 1.80;
      const ym = 0.5 * (y0 + y1), zm = 0.5 * (z0 + z1);
      const pId = (r % 2) * 2 + (c % 2);
      const pulse = 0.08 * Math.sin(tNow * 7.0 + pId * 1.5);
      const vCell = (uStag / 10.0) * (0.90 + 0.14 * (1 - r / 7)) + pulse;
      const q0 = project(-1.15, y0, z0, yawCam, pitchCam), q1 = project(-1.15, y1, z0, yawCam, pitchCam);
      const q2 = project(-1.15, y1, z1, yawCam, pitchCam), q3 = project(-1.15, y0, z1, yawCam, pitchCam);
      ctx.fillStyle = heatColor(vCell);
      ctx.globalAlpha = 0.85;
      ctx.beginPath();
      ctx.moveTo(q0[0], q0[1]); ctx.lineTo(q1[0], q1[1]);
      ctx.lineTo(q2[0], q2[1]); ctx.lineTo(q3[0], q3[1]); ctx.closePath();
      ctx.fill();
      ctx.globalAlpha = 0.72;
      ctx.strokeStyle = "#8cb4ec"; ctx.lineWidth = 0.75; ctx.stroke();

      // Ducted circular impeller shroud & central motor hub inside each fan cell
      const rY = (y1 - y0) * 0.38, rZ = (z1 - z0) * 0.38;
      ctx.beginPath();
      for (let s = 0; s <= 10; s++) {
        const a = (s / 10) * Math.PI * 2;
        const fp = project(-1.148, ym + rY * Math.cos(a), zm + rZ * Math.sin(a), yawCam, pitchCam);
        if (s === 0) ctx.moveTo(fp[0], fp[1]); else ctx.lineTo(fp[0], fp[1]);
      }
      ctx.closePath();
      ctx.globalAlpha = 0.42;
      ctx.strokeStyle = vCell > 0.55 ? "#ffffff" : "#09264e";
      ctx.lineWidth = 0.7;
      ctx.stroke();
      const hubF = project(-1.146, ym, zm, yawCam, pitchCam);
      ctx.fillStyle = vCell > 0.55 ? "rgba(255,255,255,0.68)" : "rgba(9,38,78,0.45)";
      ctx.beginPath(); ctx.arc(hubF[0], hubF[1], 1.6, 0, Math.PI * 2); ctx.fill();
    }
  }
  ctx.globalAlpha = 1.0;

  // Wind-Wall clean white pill callout anchored cleanly below-left of the wall frame
  const lblPt = project(-1.15, -0.15, 0.04, yawCam, pitchCam);
  const wTxt = "8×8 Staggered Wind-Wall";
  ctx.font = "700 11px -apple-system, BlinkMacSystemFont, sans-serif";
  const wtw = ctx.measureText(wTxt).width + 14;
  ctx.save();
  ctx.fillStyle = "rgba(255,255,255,0.93)";
  ctx.strokeStyle = "#8cb4ec";
  ctx.lineWidth = 1.2;
  ctx.beginPath(); ctx.roundRect(lblPt[0] - wtw / 2, lblPt[1] + 6, wtw, 20, 6); ctx.fill(); ctx.stroke();
  ctx.fillStyle = "#075cd6";
  ctx.textAlign = "center";
  ctx.fillText(wTxt, lblPt[0], lblPt[1] + 19.5);
  ctx.restore();
  ctx.textAlign = "left";

  // Animated aerodynamic wind streamlines with crisp arrowheads
  ctx.strokeStyle = "rgba(7, 92, 214, 0.50)";
  ctx.lineWidth = 1.8;
  [-0.62, 0, 0.62].forEach(ry => {
    [0.58, 1.12, 1.66].forEach(rz => {
      const x0 = -1.08 + ((tNow * Math.max(0.9, 0.48 * uStag) + 0.35*(ry+rz) + 5) % 2.05);
      const a = project(x0, ry, rz, yawCam, pitchCam);
      const b = project(x0 + 0.28, ry, rz, yawCam, pitchCam);
      ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
      const ang = Math.atan2(b[1] - a[1], b[0] - a[0]);
      ctx.beginPath();
      ctx.moveTo(b[0], b[1]);
      ctx.lineTo(b[0] - 6*Math.cos(ang - 0.5), b[1] - 6*Math.sin(ang - 0.5));
      ctx.moveTo(b[0], b[1]);
      ctx.lineTo(b[0] - 6*Math.cos(ang + 0.5), b[1] - 6*Math.sin(ang + 0.5));
      ctx.stroke();
    });
  });

  // Reference path & A/B flight trails
  const drawTrail = (arr, col, dash, upto, lw) => {
    ctx.strokeStyle = col; ctx.lineWidth = lw; ctx.setLineDash(dash);
    ctx.beginPath();
    for (let i = 0; i <= upto; i++) {
      const p = project(arr[i][0], arr[i][1], Math.max(0.02, arr[i][2]), yawCam, pitchCam);
      if (i === 0) ctx.moveTo(p[0], p[1]); else ctx.lineTo(p[0], p[1]);
    }
    ctx.stroke(); ctx.setLineDash([]);
  };
  drawTrail(sc.pos_ref, "rgba(180, 83, 9, 0.72)", [5, 4], N - 1, 2.0);
  drawTrail(sc.pos_a, "rgba(200, 30, 58, 0.78)", [6, 4], k, 2.4);
  drawTrail(sc.pos_b, "rgba(2, 132, 107, 0.96)", [], k, 2.8);

  // Target hover marker
  const tRef = project(sc.pos_ref[k][0], sc.pos_ref[k][1], sc.pos_ref[k][2], yawCam, pitchCam);
  ctx.strokeStyle = "#b45309"; ctx.lineWidth = 1.8;
  ctx.beginPath(); ctx.arc(tRef[0], tRef[1], 7, 0, Math.PI * 2); ctx.stroke();

  // Draw twin 3D quadrotors with short clear tags
  const shortA = sc.label_a.includes("Before") ? "Before B3" : (sc.label_a.includes("LQI") ? "LQI" : "PID");
  const shortB = sc.label_b.includes("After") ? "After B3" : "Geo-LESO";
  drawQuad(ctx, sc.pos_a[k], sc.quat_a[k], "#c81e3a", shortA, yawCam, pitchCam, tNow,  1);
  drawQuad(ctx, sc.pos_b[k], sc.quat_b[k], "#02846b", shortB, yawCam, pitchCam, tNow, -1);

  // 2. 8x8 Fan Wall Heatmap
  const ch = gH.ctx;
  ch.clearRect(0, 0, gH.w, gH.h);
  ch.fillStyle = "#f4f9ff"; ch.fillRect(0, 0, gH.w, gH.h);
  const cell = gH.w / 8;
  for (let r = 0; r < 8; r++) {
    for (let c = 0; c < 8; c++) {
      const pId = (r % 2) * 2 + (c % 2);
      const pulse = 0.08 * Math.sin(tNow * 6.5 + pId * 1.4);
      const val = (uStag / 10.0) * (0.90 + 0.14 * (1 - r / 7)) + pulse;
      ch.fillStyle = heatColor(val);
      ch.beginPath();
      ch.roundRect(c * cell + 1.2, r * cell + 1.2, cell - 2.4, cell - 2.4, 3);
      ch.fill();
      ch.fillStyle = val > 0.50 ? "rgba(255,255,255,0.95)" : "rgba(9,38,78,0.72)";
      ch.font = "700 8.5px ui-monospace, Menlo, monospace";
      ch.fillText(`P${pId+1}`, c * cell + 4, r * cell + 13.5);
    }
  }

  // 3. Wind-Wall Pitot Scope (BreakPoint Cobalt vs Warm Amber)
  renderScope(gW, sc.t, [
    { data: sc.pitot_sync, color: "#b45309", dash: [5, 4], width: 2.0 },
    { data: sc.pitot_stag, color: "#075cd6", width: 2.6 }
  ], 0, 10.5, k, "m/s");

  // 4. LESO Force Identification Scope (Deep Navy vs Emerald)
  const fMax = Math.max(80, ...sc.f_wind_x.map(Math.abs), ...sc.f_hat_x.map(Math.abs)) * 1.15;
  renderScope(gF, sc.t, [
    { data: sc.f_wind_x, color: "#09264e", width: 2.2 },
    { data: sc.f_hat_x,  color: "#02846b", dash: [5, 3], width: 2.5 }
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

document.getElementById("playBtn").addEventListener("click", e => {
  playing = !playing;
  e.target.textContent = playing ? "Pause" : "Play";
});
document.getElementById("resetBtn").addEventListener("click", () => { frameIdx = 0; render(); });
document.querySelectorAll(".speed-btn").forEach(btn => {
  btn.addEventListener("click", () => {
    speed = parseFloat(btn.dataset.speed);
    document.querySelectorAll(".speed-btn").forEach(b => b.classList.toggle("on", b === btn));
  });
});
slider.addEventListener("input", e => {
  playing = false;
  document.getElementById("playBtn").textContent = "Play";
  frameIdx = parseFloat(e.target.value);
  render();
});

// Clean programmatic playback API for headless 30fps BreakPoint video recording & QA
window.gustBreakReplay = {
  getState: () => ({ scenario: curKey, frame: Math.floor(frameIdx), totalFrames: REPLAY_DATA.scenarios[curKey].t.length, playing, scenarios: scKeys }),
  setScenario: (k) => { selectScenario(k); },
  setPlaying: (v) => { playing = Boolean(v); document.getElementById("playBtn").textContent = playing ? "Pause" : "Play"; },
  setFrame: (idx) => { frameIdx = Math.max(0, Math.min(REPLAY_DATA.scenarios[curKey].t.length - 1, idx)); render(); },
  setOrbit: (yaw, pitch) => { userYaw = yaw; userPitch = pitch; render(); },
  setEmbedMode: (on) => { document.body.classList.toggle("embed-mode", Boolean(on)); render(); }
};

buildTabs();
selectScenario(curKey);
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

    trace_raw = "[]"
    if TRACE_JSON.exists():
        trace_raw = TRACE_JSON.read_text(encoding="utf-8").strip()
        json.loads(trace_raw)

    hall_raw = "[]"
    if HALL_JSON.exists():
        hall_raw = HALL_JSON.read_text(encoding="utf-8").strip()
        json.loads(hall_raw)

    html = (
        HTML_TEMPLATE
        .replace("__REPLAY_JSON_PLACEHOLDER__", raw)
        .replace("__TRACE_JSON_PLACEHOLDER__", trace_raw)
        .replace("__HALL_JSON_PLACEHOLDER__", hall_raw)
    )
    OUT_HTML.parent.mkdir(parents=True, exist_ok=True)
    OUT_HTML.write_text(html, encoding="utf-8")
    kb = OUT_HTML.stat().st_size / 1024.0
    print(f"Built BreakPoint-editorial white-blue 3D interactive HTML replay: {OUT_HTML} ({kb:.1f} KB)")


if __name__ == "__main__":
    main()
