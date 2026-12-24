import { interpolateReplay, observationWorldPosition } from "./replay.js";

const BASE_PATH = document.querySelector('meta[name="mosaic-base-path"]')?.content || "";
const withBase = (path) => `${BASE_PATH}${path}`;
let replayIndexPromise = null;

const $ = (selector, parent = document) => parent.querySelector(selector);
const safe = (value) => String(value ?? "—").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c]);
const api = async (path) => {
  let resource = path;
  if (BASE_PATH) {
    const request = new URL(path, location.origin);
    if (request.pathname === "/api/summary") resource = "/data/summary.json";
    else if (request.pathname === "/api/experiments") resource = "/data/experiments.json";
    else if (request.pathname === "/api/replay") {
      replayIndexPromise ||= fetch(withBase("/data/replay-index.json")).then((response) => {
        if (!response.ok) throw new Error(`Request failed (${response.status})`);
        return response.json();
      });
      const index = await replayIndexPromise;
      const file = index[request.searchParams.get("id") || ""];
      if (!file) throw new Error("Recorded experiment not found");
      resource = `/data/replays/${file}.json`;
    } else throw new Error("Static data route not found");
  }
  const response = await fetch(withBase(resource), { headers: { Accept: "application/json" } });
  if (!response.ok) {
    const body = await response.json().catch(() => ({}));
    throw new Error(body.detail || body.error || `Request failed (${response.status})`);
  }
  return response.json();
};

function header(active = "") {
  return `<header class="site-header"><a class="brand" href="${withBase("/")}" aria-label="MOSAIC home"><span class="brand-mark">M/</span><span><span class="brand-name">MOSAIC</span><span class="brand-sub">Autonomous systems research</span></span></a><details class="nav-menu"><summary aria-label="Toggle main navigation">Menu</summary><nav class="nav" aria-label="Main navigation"><a href="${withBase("/method")}" ${active === "method" ? 'aria-current="page"' : ""}>System</a><a href="${withBase("/experiments")}" ${active === "experiments" ? 'aria-current="page"' : ""}>Evidence</a><a href="${withBase("/simulator")}" ${active === "simulator" ? 'aria-current="page"' : ""}>Replay</a><a class="nav-cta" href="${withBase("/simulator")}">Open simulation</a></nav></details></header>`;
}

const pipeline = [
  ["01", "Perception", "Normalizes synthetic camera and LiDAR range/bearing observations."],
  ["02", "Sensor fusion", "Covariance-gated fusion combines heterogeneous detections."],
  ["03", "Object tracking", "CV Kalman filtering and Hungarian association maintain tracks."],
  ["04", "World model", "A typed scene state carries tracked objects and ego odometry."],
  ["05", "Temporal memory", "Track freshness and confidence support persistence through loss."],
  ["06", "Occlusion reasoning", "Visibility and track transitions identify occluded or stale objects."],
  ["07", "Behaviour prediction", "CV, CTRV or lane-following hypotheses generate trajectories."],
  ["08", "Uncertainty", "Prediction and state covariance travel with object estimates."],
  ["09", "Risk assessment", "TTC, separation, uncertainty and sensor health inform risk."],
  ["10", "Decision-making", "A state machine selects behavior and target speed."],
  ["11", "Motion planning", "Sampled candidate trajectories are evaluated against the scene."],
  ["12", "Vehicle control", "PID and pure pursuit convert the selected plan into commands."],
  ["13", "Safety monitoring", "Independent checks approve or replace a proposed command."],
  ["14", "Evaluation", "Ground truth is used in isolated simulation scoring and artifacts."],
];

function drawScene(canvas, frame, config, options = {}) {
  if (!canvas || !frame) return;
  const rect = canvas.getBoundingClientRect();
  if (!rect.width || !rect.height) return;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const width = Math.round(rect.width * dpr);
  const height = Math.round(rect.height * dpr);
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const w = rect.width;
  const h = rect.height;
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = "#f1f7fc";
  ctx.fillRect(0, 0, w, h);

  const egoX = frame.ego.pose.x_m;
  const egoY = frame.ego.pose.y_m;
  const scale = Math.min(w / 64, h / 18);
  const cx = w * 0.48;
  const cy = h * 0.55;
  const sx = (x) => cx + (x - egoX) * scale;
  const sy = (y) => cy - (y - egoY) * scale;
  const map = config.map || {};
  const laneW = map.lane_width_m || 3.5;
  const roadTop = sy(laneW);
  const roadBottom = sy(-laneW);
  ctx.fillStyle = "#dce9f3";
  ctx.fillRect(0, roadTop, w, roadBottom - roadTop);
  ctx.fillStyle = "#f7fbff";
  ctx.fillRect(0, roadTop, w, 1);
  ctx.fillRect(0, roadBottom - 1, w, 1);
  ctx.strokeStyle = "#91abc0";
  ctx.lineWidth = 1;
  ctx.setLineDash([12, 12]);
  ctx.beginPath();
  ctx.moveTo(0, sy(0));
  ctx.lineTo(w, sy(0));
  ctx.stroke();
  ctx.setLineDash([]);
  for (let meter = Math.floor(egoX - 24); meter < egoX + 43; meter += 18) {
    const x = sx(meter);
    ctx.fillStyle = "#9ab4c9";
    ctx.fillRect(x, roadBottom + 10, 1, 14);
    ctx.fillRect(x, roadTop - 23, 1, 14);
  }

  if (options.truth) {
    for (const agent of frame.agents || []) {
      const className = agent.class_label;
      if (className === "pedestrian") {
        drawPedestrian(ctx, sx(agent.pose.x_m), sy(agent.pose.y_m), scale, agent.id, true);
      } else {
        drawVehicle(ctx, sx(agent.pose.x_m), sy(agent.pose.y_m), agent.pose.yaw_rad, scale,
          agent.shape?.length_m || 4.5, agent.shape?.width_m || 2, "#7ba7cc", agent.id, true);
      }
    }
  }

  if (options.detections) {
    for (const sensor of frame.sensors || []) {
      for (const observation of sensor.observations || []) {
        if (typeof observation.range_m !== "number" || typeof observation.bearing_rad !== "number") continue;
        const p = observationWorldPosition(sensor, observation);
        crossMark(ctx, sx(p.x_m), sy(p.y_m), observation.class_label || "OBS", "#d59a5a");
      }
    }
  }

  if (options.tracks) {
    for (const track of frame.tracks || []) {
      const state = track.state_mean || [];
      if (state.length < 4) continue;
      const x = sx(state[0]);
      const y = sy(state[1]);
      const vx = state[2];
      const vy = state[3];
      ctx.strokeStyle = "#236eae";
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.arc(x, y, 5, 0, Math.PI * 2);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(x, y);
      ctx.lineTo(sx(state[0] + vx * 1.2), sy(state[1] + vy * 1.2));
      ctx.stroke();
      ctx.fillStyle = "#205d92";
      ctx.font = "9px ui-monospace, monospace";
      ctx.fillText(track.track_id, x + 8, y - 7);
    }
  }

  if (options.predictions) {
    for (const prediction of frame.predictions || []) {
      const points = prediction.positions_xy_m || [];
      if (!points.length) continue;
      ctx.strokeStyle = "rgba(21, 115, 201, .78)";
      ctx.lineWidth = 1.4;
      ctx.setLineDash([5, 5]);
      ctx.beginPath();
      points.forEach((point, i) => i ? ctx.lineTo(sx(point[0]), sy(point[1])) : ctx.moveTo(sx(point[0]), sy(point[1])));
      ctx.stroke();
      ctx.setLineDash([]);
      const cov = prediction.covariances_xy_m2?.[Math.min(5, (prediction.covariances_xy_m2?.length || 1) - 1)];
      const point = points[Math.min(5, points.length - 1)];
      if (cov && point && options.uncertainty) {
        const rx = Math.max(3, Math.sqrt(Math.max(0, cov[0])) * scale);
        const ry = Math.max(3, Math.sqrt(Math.max(0, cov[2])) * scale);
        ctx.strokeStyle = "rgba(38, 140, 221, .42)";
        ctx.beginPath();
        ctx.ellipse(sx(point[0]), sy(point[1]), rx, ry, 0, 0, Math.PI * 2);
        ctx.stroke();
      }
      ctx.fillStyle = "#245b83";
      ctx.font = "8px ui-monospace, monospace";
      ctx.fillText(`${prediction.object_id} · ${Number(prediction.horizon_s || 0).toFixed(1)}s`, sx(points[0][0]) + 6, sy(points[0][1]) - 5);
    }
  }

  if (options.plan && frame.plan?.selected_id) {
    const chosen = frame.plan.selected_candidate;
    const states = chosen?.states || [];
    if (states.length) {
      ctx.strokeStyle = "#0876e1";
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      states.forEach((state, i) => i ? ctx.lineTo(sx(state.x_m), sy(state.y_m)) : ctx.moveTo(sx(state.x_m), sy(state.y_m)));
      ctx.stroke();
    }
  }

  drawVehicle(ctx, sx(egoX), sy(egoY), frame.ego.pose.yaw_rad, scale, 4.5, 2.0, "#1377d5", "EGO", false);
  ctx.fillStyle = "#164d79";
  ctx.font = "600 9px ui-monospace, monospace";
  ctx.fillText("EGO", sx(egoX) + 17, sy(egoY) + 3);

  const horizon = frame.predictions?.[0]?.horizon_s;
  ctx.fillStyle = "#69849b";
  ctx.font = "9px ui-monospace, monospace";
  ctx.fillText(`WORLD ENU · ${Number(frame.timestamp_s).toFixed(2)} s`, 14, h - 15);
  ctx.fillText(horizon ? `PREDICTION HORIZON ${horizon.toFixed(1)} s` : "NO PREDICTION AT THIS FRAME", Math.max(14, w - 224), h - 15);
}

function drawVehicle(ctx, x, y, yaw, scale, lengthM, widthM, color, label, ghost) {
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(-(yaw || 0));
  const length = Math.max(11, lengthM * scale);
  const width = Math.max(7, widthM * scale);
  ctx.fillStyle = ghost ? "rgba(49, 117, 169, .14)" : "#3278b4";
  ctx.strokeStyle = ghost ? "#799bb8" : color;
  ctx.lineWidth = 1.1;
  ctx.beginPath();
  ctx.roundRect(-length / 2, -width / 2, length, width, Math.min(5, width / 3));
  ctx.fill(); ctx.stroke();
  ctx.fillStyle = ghost ? "#8fb5d3" : "#dff2ff";
  ctx.fillRect(length * .15, -width * .34, length * .22, width * .68);
  ctx.restore();
  if (label && !ghost) {
    ctx.fillStyle = "#ceccc4";
    ctx.font = "8px ui-monospace, monospace";
    ctx.fillText(label, x - 18, y - 10);
  }
}

function drawPedestrian(ctx, x, y, scale, id, ghost) {
  ctx.beginPath();
  ctx.arc(x, y, Math.max(3.4, .3 * scale), 0, Math.PI * 2);
  ctx.fillStyle = ghost ? "rgba(38, 111, 166, .3)" : "#1377d5";
  ctx.fill();
  if (!ghost) {
    ctx.fillStyle = "#d7d5cc";
    ctx.font = "8px ui-monospace, monospace";
    ctx.fillText(id, x + 6, y - 5);
  }
}

function crossMark(ctx, x, y, label, color) {
  ctx.strokeStyle = color; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(x - 4, y); ctx.lineTo(x + 4, y); ctx.moveTo(x, y - 4); ctx.lineTo(x, y + 4); ctx.stroke();
  ctx.fillStyle = color; ctx.font = "8px ui-monospace, monospace"; ctx.fillText(label, x + 5, y - 4);
}

function footer() {
  return `<footer class="footer"><span>MOSAIC · Multidimensional Autonomous Systems for Intelligent Control</span><span class="footer-links"><a href="${withBase("/method")}">Architecture</a><a href="${withBase("/experiments")}">Evaluation evidence</a><a href="${withBase("/simulator")}">Recorded replay</a></span><span>Research simulation · synthetic sensors</span></footer>`;
}

function metric(value, digits = 2, suffix = "") {
  if (typeof value !== "number" || !Number.isFinite(value)) return "—";
  if (value < 0) return "not evaluated";
  return `${value.toFixed(digits)}${suffix}`;
}

function experimentMetric(run, key) {
  if (key === "wall_time_s") return metric(run.wall_time_s, 3, " s");
  const value = run.metrics[key];
  if (key === "min_ttc_s" && (run.evaluation_mode === "open_loop" || value >= 999)) {
    return "not assessed";
  }
  return metric(value, 3);
}

async function landing() {
  const root = $("#app");
  root.innerHTML = `${header()}<main><section class="hero hero-cinematic"><div class="hero-image" role="img" aria-label="Electric blue autonomous car rendered in a night driving scene"></div><div class="hero-data"><div class="hero-runline"><span class="live-dot"></span><span id="hero-run-label">RECORDED SIMULATION REPLAY</span><span id="hero-time">Loading replay�</span></div><div class="hero-callout callout-speed"><span class="callout-icon">&#8599;</span><span class="callout-label">Ego speed</span><strong id="hero-speed">�</strong><i class="callout-line"></i></div><div class="hero-callout callout-track"><span class="callout-icon">&#9678;</span><span class="callout-label">Estimated tracks</span><strong id="hero-tracks">�</strong><i class="callout-line"></i></div><div class="hero-stats"><div><strong id="hero-runs">65</strong><span>Recorded runs</span></div><div><strong id="hero-closed">30</strong><span>Closed-loop baselines</span></div><div><strong id="hero-collisions">0</strong><span>Collisions D1�D6</span></div></div><span class="hero-source">RECORDED SIMULATION � SYNTHETIC SENSORS</span></div><div class="hero-copy"><div class="eyebrow">Autonomous systems / MOSAIC</div><h1>Driving change<br><span>in how we live.</span></h1><p>Getting autonomous vehicles onto the road takes more than a promising prototype. We are building observable systems and evidence for every decision.</p><div class="hero-accordion"><details open><summary>Better safety</summary><p>Review logged risk, proposed control, and independent safety verdicts together in the recorded replay.</p></details><details><summary>Best quality</summary><p>Compare repeatable scenario results with their evaluation mode, seed, and run provenance attached.</p></details><details><summary>Easy living</summary><p>Follow how perception, tracking, prediction, planning, and control work together in simulation.</p></details><details><summary>Smart outlook</summary><p>See clear boundaries between measured simulation results and features the campaign did not assess.</p></details></div><div class="hero-actions"><a class="button-primary" href="${withBase("/simulator")}">Explore self driving <span aria-hidden="true">&#8599;</span></a></div><div class="hero-caption">RECORDED RESEARCH SIMULATION � NOT A LIVE VEHICLE</div></div></section><section class="section" id="system"><div class="section-heading"><div><div class="eyebrow">01 / System architecture</div><h2>One closed loop. Every decision accounted for.</h2></div><p>Each stage is grounded in the Python simulation and its recorded outputs. The experience exposes what the implementation runs today, not a roadmap presented as capability.</p></div><div class="architecture-grid">${pipeline.map(([n, title, desc]) => `<article class="arch-item"><span class="arch-no">${n}</span><h3>${safe(title)}</h3><p>${safe(desc)}</p></article>`).join("")}</div></section><section class="section"><div class="section-heading"><div><div class="eyebrow">02 / Evaluation evidence</div><h2>Evidence with its scenario attached.</h2></div><p>Five-seed local simulation campaign. Open-loop and closed-loop results are kept separate; sensor observations and semantic labels are synthetic.</p></div><div class="evidence-band" id="evidence-stats"><div class="evidence-stat"><strong>—</strong><span>Evaluation runs</span></div><div class="evidence-stat"><strong>—</strong><span>Closed-loop baseline runs</span></div><div class="evidence-stat"><strong>—</strong><span>Recorded collisions in D1–D6</span></div><div class="evidence-stat"><strong>—</strong><span>Paired D5 native speedup</span></div></div><div class="research-warning">30 closed-loop baseline runs recorded zero collisions across D1–D6. S2 is an open-loop baseline and collided in every seed. These are bounded synthetic simulation results, not a real-world safety claim.</div></section><section class="section"><div class="section-heading"><div><div class="eyebrow">03 / Scenario results</div><h2>Different conditions. Different evidence.</h2></div><p>Each row reports mean results across five seeds. S1 and S2 are open-loop; D1–D6 are closed-loop. S2 collisions must not be attributed to closed-loop autonomy.</p></div><div class="scenario-table-wrap"><table class="scenario-table"><thead><tr><th>Scenario</th><th>Mode</th><th>Collision events / run</th><th>Min OBB clearance</th><th>Route progress</th><th>Position RMSE</th></tr></thead><tbody id="scenario-results"><tr><td colspan="6">Loading local evaluation evidence…</td></tr></tbody></table></div><div class="research-warning">Perception uses synthetic observations. D3 and D6 sensor recall is low under configured degradation. The displayed metrics do not establish camera or LiDAR accuracy.</div></section><section class="section"><div class="section-heading"><div><div class="eyebrow">04 / Follow a run</div><h2>Inspect the recorded state, frame by frame.</h2></div><p>Tracks, sensor observations, predictions, selected planner trajectory, risk, controller output and safety verdict are loaded from one synchronized recorded experiment.</p></div><div class="architecture-flow"><div class="flow-node">01 / OBSERVE<small>Synthetic sensor replay</small></div><div class="flow-node">02 / ESTIMATE<small>Tracks + world state</small></div><div class="flow-node">03 / PREDICT<small>Recorded hypotheses</small></div><div class="flow-node">04 / ASSESS<small>Logged risk + TTC</small></div><div class="flow-node">05 / PLAN<small>Selected trajectory</small></div><div class="flow-node">06 / ACT<small>Proposed + applied command</small></div><div class="flow-node">07 / VERIFY<small>Safety verdict</small></div></div><div class="hero-actions"><a class="button-primary" href="${withBase("/simulator")}">Open the simulation replay</a><a class="button-secondary experiments-link" href="${withBase("/experiments")}">Inspect all experiments</a></div></section></main>${footer()}`;

  try {
    const [summary, runs] = await Promise.all([api("/api/summary"), api("/api/experiments")]);
    const closed = summary.scenario_results;
    const closedRuns = Object.entries(closed).filter(([, r]) => r.mode === "closed_loop");
    const collisions = closedRuns.reduce((sum, [, r]) => sum + r.metrics.collision_count.mean * r.n, 0);
    const speed = summary.execution_provenance_summary.native_python_d5_paired_end_to_end_speedup.median;
    $("#evidence-stats").innerHTML = [[summary.individual_run_count, "Evaluation runs"], [closedRuns.reduce((s, [, r]) => s + r.n, 0), "Closed-loop baseline runs"], [collisions, "Recorded collisions in D1–D6"], [`${speed.toFixed(2)}×`, "Paired D5 native speedup"]].map(([v, label]) => `<div class="evidence-stat"><strong>${safe(v)}</strong><span>${safe(label)}</span></div>`).join("");
    $("#scenario-results").innerHTML = Object.entries(closed).sort((a, b) => a[0].localeCompare(b[0])).map(([id, r]) => `<tr><td>${safe(id)}</td><td>${safe(r.mode)}</td><td class="${r.metrics.collision_count.mean ? "status-fail" : "status-pass"}">${metric(r.metrics.collision_count.mean, 1)}</td><td>${metric(r.metrics.min_ego_gt_clearance_m.mean, 2, " m")}</td><td>${metric(r.metrics.route_completion.mean * 100, 1, "%")}</td><td>${metric(r.metrics.pos_rmse_m.mean, 3, " m")}</td></tr>`).join("");
    const heroRun = runs.find((r) => r.variant === "full_system_native" && r.scenario_id === "D1_bus_occluded_pedestrian" && r.seed === 101);
    if (heroRun) {
      const data = await api(`/api/replay?id=${encodeURIComponent(heroRun.id)}`);
      $("#hero-run-label").textContent = `RECORDED REPLAY · ${data.experiment.scenario_id} · SEED ${data.experiment.seed}`;
      $("#hero-runs").textContent = String(runs.length);
      $("#hero-closed").textContent = String(closedRuns.reduce((total, [, result]) => total + result.n, 0));
      $("#hero-collisions").textContent = String(collisions);
      let start = null;
      const duration = data.frames.at(-1)?.timestamp_s || 1;
      const tick = (now) => {
        if (start === null) start = now;
        const time = ((now - start) / 5000) % duration;
        const frame = interpolateReplay(data.frames, time);
        $("#hero-speed").textContent = `${frame.ego.speed_m_s.toFixed(1)} m/s`;
        $("#hero-tracks").textContent = String(frame.tracks.length);
        $("#hero-time").textContent = `SIM TIME ${time.toFixed(1)} S · FRAME ${frame.frame_id}`;
        if (!window.matchMedia("(prefers-reduced-motion: reduce)").matches) requestAnimationFrame(tick);
      };
      requestAnimationFrame(tick);
    }
  } catch (error) {
    $("#evidence-stats").innerHTML = `<div class="error-state">Recorded evidence unavailable: ${safe(error.message)}. Start the local MOSAIC web server from the repository root.</div>`;
    $("#hero-time").textContent = "REPLAY UNAVAILABLE";
  }
}

function experimentOption(run) {
  const actual = run.actual_execution_provenance.actual_execution_mode;
  return `<option value="${safe(run.id)}">${safe(run.scenario_id)} · seed ${run.seed} · ${safe(run.evaluation_mode)} · ${safe(actual)} · ${safe(run.variant)}</option>`;
}

function inspectorMarkup(frame, selectedId) {
  const items = [
    ...(frame.tracks || []).map((track) => ({ id: track.track_id, label: `${track.track_id} · ${track.class_label || "track"}`, kind: "track", value: track })),
    ...(frame.world_state?.objects || []).map((object) => ({ id: object.stable_id, label: `${object.stable_id} · ${object.class_label}`, kind: "world", value: object })),
  ];
  const selected = items.find((x) => x.id === selectedId);
  let details = "Select an estimated track to inspect its recorded state.";
  if (selected?.kind === "track") {
    const t = selected.value;
    details = `${t.track_id}\nclass ${t.class_label || "—"} · confidence ${metric(t.confidence, 2)}\nposition ${metric(t.state_mean?.[0], 2)}, ${metric(t.state_mean?.[1], 2)} m\nvelocity ${metric(t.state_mean?.[2], 2)}, ${metric(t.state_mean?.[3], 2)} m/s\nmissed frames ${t.misses}`;
  } else if (selected?.kind === "world") {
    const o = selected.value;
    details = `${o.stable_id} · ${o.source_track_id}\nclass ${o.class_label} · confidence ${metric(o.confidence, 2)}\nposition ${metric(o.state_mean?.[0], 2)}, ${metric(o.state_mean?.[1], 2)} m\nvelocity ${metric(o.state_mean?.[2], 2)}, ${metric(o.state_mean?.[3], 2)} m/s\nsource ${o.information_source} · ${o.status}\nheading ${metric(o.heading_rad, 2)} rad`;
  }
  return `<div class="object-list">${items.length ? items.map((x) => `<button class="object-button" data-object-id="${safe(x.id)}" aria-pressed="${x.id === selectedId}">${safe(x.label)}</button>`).join("") : `<span class="object-inspector">No tracked objects in this recorded frame.</span>`}</div><div class="object-inspector">${safe(details)}</div>`;
}

async function simulator() {
  const root = $("#app");
  root.innerHTML = `${header("simulator")}<main class="sim-shell"><div class="sim-topline"><div class="sim-title"><div class="eyebrow">Recorded experiment environment</div><h1>Simulation replay</h1><p>Telemetry follows the selected experiment timestamp. No live autonomous run is connected.</p></div><div class="sim-controls-top"><label class="sr-only" for="run-select">Recorded experiment</label><select id="run-select" class="select-control" aria-label="Choose recorded experiment"><option>Loading experiments…</option></select><a href="/experiments" class="button-secondary">Compare results</a></div></div><div id="replay-app"><div class="empty-state">Loading experiment records…</div></div></main>${footer()}`;
  try {
    const runs = await api("/api/experiments");
    const queryId = new URLSearchParams(location.search).get("id");
    const defaultRun = runs.find((r) => r.id === queryId) || runs.find((r) => r.variant === "full_system_native" && r.scenario_id === "D1_bus_occluded_pedestrian" && r.seed === 101);
    $("#run-select").innerHTML = runs.map(experimentOption).join("");
    if (defaultRun) $("#run-select").value = defaultRun.id;
    let data = null;
    let playhead = 0;
    let speed = 1;
    let playing = false;
    let lastNow = null;
    let selectedObject = null;
    let raf = 0;

    const load = async (key) => {
      playing = false;
      cancelAnimationFrame(raf);
      const target = $("#replay-app");
      target.innerHTML = `<div class="empty-state">Loading recorded frames and subsystem outputs…</div>`;
      try {
        data = await api(`/api/replay?id=${encodeURIComponent(key)}`);
        playhead = data.frames[0]?.timestamp_s || 0;
        selectedObject = null;
        history.replaceState({}, "", `${withBase("/simulator")}?id=${encodeURIComponent(key)}`);
        drawLayout();
      } catch (error) {
        target.innerHTML = `<div class="error-state">Could not load this replay: ${safe(error.message)}</div>`;
      }
    };

    const drawLayout = () => {
      const rec = data.experiment;
      const finalFrame = data.frames.at(-1);
      $("#replay-app").innerHTML = `<div class="sim-layout"><section class="sim-main"><div class="scene-panel"><div class="scene-header"><span class="scene-tag">${safe(rec.scenario_id)} · SEED ${rec.seed}</span><span class="scene-tag">FRAME <b id="frame-index">0</b></span></div><canvas id="simulation-canvas" aria-label="Top-down recorded MOSAIC simulation with actual subsystem overlays"></canvas></div><div class="overlay-bar"><label class="toggle"><input data-overlay="truth" type="checkbox" checked> simulation state</label><label class="toggle"><input data-overlay="tracks" type="checkbox" checked> tracks</label><label class="toggle"><input data-overlay="detections" type="checkbox"> sensor observations</label><label class="toggle"><input data-overlay="predictions" type="checkbox" checked> predictions</label><label class="toggle"><input data-overlay="plan" type="checkbox" checked> selected plan</label><label class="toggle"><input data-overlay="uncertainty" type="checkbox"> uncertainty</label></div><div class="timeline"><div class="timeline-row"><button class="play-button" id="play-control" aria-label="Play or pause recorded simulation">PLAY</button><button class="play-button" id="restart-control" aria-label="Restart recorded simulation">RESET</button><input id="timeline-control" type="range" min="0" max="${Math.max(0, data.frames.length - 1)}" step="1" value="0" aria-label="Simulation replay timeline"><select class="speed-select" id="speed-control" aria-label="Playback speed"><option value="0.5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="4">4×</option></select><span class="time-label" id="time-display">00.00 / ${Number(finalFrame?.timestamp_s || 0).toFixed(2)} s</span></div><div class="timeline-caption"><span>RECORDED TIMESTAMPS · INTERPOLATION ONLY BETWEEN SAVED STATES</span><span id="mode-display">${safe(rec.evaluation_mode.toUpperCase())} · ${safe(rec.actual_execution_provenance.actual_execution_mode.toUpperCase())}</span></div></div></section><aside class="telemetry-panel"><section class="panel-section"><div class="panel-label">Current replay state</div><div class="telemetry-grid"><div class="telemetry-cell"><strong id="ego-speed">—</strong><span>EGO SPEED · M/S</span></div><div class="telemetry-cell"><strong id="track-count">—</strong><span>ESTIMATED TRACKS</span></div><div class="telemetry-cell"><strong id="planner-status">—</strong><span>PLANNER</span></div><div class="telemetry-cell"><strong id="collision-state">—</strong><span>COLLISION EVENT</span></div></div></section><section class="panel-section"><div class="panel-label">Recorded risk assessment</div><div id="risk-data"></div></section><section class="panel-section"><div class="panel-label">Safety monitor</div><div id="safety-data"></div></section><section class="panel-section"><div class="panel-label">Estimated object inspection</div><div id="object-data"></div></section><section class="panel-section"><div class="panel-label">Run provenance</div><div class="object-inspector">${safe(rec.variant)}\nrequested ${safe(rec.requested_execution_mode)} / actual ${safe(rec.actual_execution_provenance.actual_execution_mode)}\nnative calls ${rec.actual_execution_provenance.native_operations_invoked}\nPython calls ${rec.actual_execution_provenance.python_operations_invoked}\nconfig ${safe(rec.config_hash.slice(0, 16))}…</div></section></aside></div>`;
      const canvas = $("#simulation-canvas");
      const draw = (now) => {
        raf = 0;
        if (!data || !canvas.isConnected || !playing) return;
        if (lastNow !== null) {
          playhead += Math.max(0, (now - lastNow) / 1000) * speed;
          const end = data.frames.at(-1)?.timestamp_s || 0;
          if (playhead >= end) {
            playhead = end;
            playing = false;
            $("#play-control").textContent = "PLAY";
          }
        }
        lastNow = now;
        const frame = interpolateReplay(data.frames, playhead);
        if (frame) updateFrame(frame);
        if (playing) raf = requestAnimationFrame(draw);
        else lastNow = null;
      };
      const updateFrame = (frame) => {
        const toggles = Object.fromEntries([...document.querySelectorAll("[data-overlay]")].map((x) => [x.dataset.overlay, x.checked]));
        drawScene(canvas, frame, data.config, toggles);
        const idx = data.frames.findIndex((x) => x.timestamp_s > playhead);
        const currentIndex = Math.max(0, idx < 0 ? data.frames.length - 1 : idx - 1);
        $("#frame-index").textContent = String(frame.frame_id);
        $("#timeline-control").value = String(currentIndex);
        $("#time-display").textContent = `${frame.timestamp_s.toFixed(2)} / ${Number(data.frames.at(-1)?.timestamp_s || 0).toFixed(2)} s`;
        $("#ego-speed").textContent = metric(frame.ego.speed_m_s, 1);
        $("#track-count").textContent = String(frame.tracks?.length || 0);
        $("#planner-status").textContent = frame.plan?.planning_status || "not active";
        $("#collision-state").textContent = (frame.events || []).some((x) => ["collision_aabb", "collision_proxy"].includes(x.type)) ? "EVENT" : "CLEAR";
        const risk = frame.risk;
        $("#risk-data").innerHTML = risk ? `<div class="risk-line"><span>MIN TTC</span><strong>${risk.min_ttc_s >= 999 ? "not assessed" : `${metric(risk.min_ttc_s, 2)} s`}</strong></div><div class="risk-line"><span>SEPARATION</span><strong>${risk.min_separation_m >= 999 ? "—" : `${metric(risk.min_separation_m, 2)} m`}</strong></div><div class="risk-line"><span>RISK</span><strong>${metric(risk.max_risk, 3)}</strong></div><div class="risk-meter"><i style="width:${Math.max(0, Math.min(100, risk.max_risk * 100))}%"></i></div>` : `<div class="object-inspector">No risk assessment in this open-loop frame.</div>`;
        const verdict = frame.safety_verdict;
        $("#safety-data").innerHTML = verdict ? `<div class="safety-state ${verdict.approved ? "" : "warning"}">${verdict.approved ? "COMMAND APPROVED" : safe(verdict.fallback_mode || "COMMAND REJECTED")}<small>${safe((verdict.reasons || []).join(" · ") || "No reasons recorded")}<br>applied ${metric(frame.applied_command?.accel_m_s2, 2)} m/s² · ${safe(frame.applied_command?.source)}</small></div>` : `<div class="safety-state">${data.experiment.evaluation_mode === "open_loop" ? "NOT ACTIVE · OPEN-LOOP" : "No verdict recorded at this frame"}</div>`;
        $("#object-data").innerHTML = inspectorMarkup(frame, selectedObject);
      };
      updateFrame(interpolateReplay(data.frames, playhead));
      $("#play-control").addEventListener("click", () => {
        playing = !playing;
        lastNow = null;
        $("#play-control").textContent = playing ? "PAUSE" : "PLAY";
        if (playing && !raf) raf = requestAnimationFrame(draw);
        if (!playing && raf) { cancelAnimationFrame(raf); raf = 0; }
      });
      $("#restart-control").addEventListener("click", () => {
        playhead = data.frames[0]?.timestamp_s || 0;
        playing = false;
        lastNow = null;
        if (raf) { cancelAnimationFrame(raf); raf = 0; }
        $("#play-control").textContent = "PLAY";
        updateFrame(interpolateReplay(data.frames, playhead));
      });
      $("#timeline-control").addEventListener("input", (event) => {
        const frame = data.frames[Number(event.target.value)];
        playhead = frame.timestamp_s;
        playing = false;
        lastNow = null;
        if (raf) { cancelAnimationFrame(raf); raf = 0; }
        $("#play-control").textContent = "PLAY";
        updateFrame(frame);
      });
      $("#speed-control").addEventListener("change", (event) => { speed = Number(event.target.value); });
      document.querySelectorAll("[data-overlay]").forEach((input) => input.addEventListener("change", () => updateFrame(interpolateReplay(data.frames, playhead))));
      $("#object-data").addEventListener("click", (event) => { const button = event.target.closest("[data-object-id]"); if (!button) return; selectedObject = button.dataset.objectId; updateFrame(interpolateReplay(data.frames, playhead)); });
    };

    $("#run-select").addEventListener("change", (event) => load(event.target.value));
    await load(defaultRun.id);
  } catch (error) {
    $("#replay-app").innerHTML = `<div class="error-state">Recorded experiments could not be loaded. ${safe(error.message)}</div>`;
  }
}

async function experimentsPage() {
  const root = $("#app");
  root.innerHTML = `${header("experiments")}<main class="section"><div class="section-heading"><div><div class="eyebrow">Recorded evaluation / 65 runs</div><h2>Inspect the evidence.</h2></div><p>All records come from the local five-seed autonomous-system evaluation. Select two runs for a side-by-side comparison. Open-loop and closed-loop modes are explicit.</p></div><div class="sim-controls-top"><select class="select-control" id="experiment-a" aria-label="First recorded run"></select><select class="select-control" id="experiment-b" aria-label="Second recorded run"></select><button class="button-primary" id="compare-button">Compare runs</button></div><div id="compare-output" class="experiment-grid" style="margin-top:20px"></div><div class="scenario-table-wrap" style="margin-top:36px"><table class="scenario-table"><thead><tr><th>Scenario</th><th>Seed</th><th>Mode</th><th>Treatment</th><th>Actual backend</th><th>Collision events</th><th>Minimum clearance</th><th>Open</th></tr></thead><tbody id="experiment-rows"><tr><td colspan="8">Loading recorded experiments…</td></tr></tbody></table></div><div class="research-warning">Synthetic observation precision/recall is not camera or LiDAR perception accuracy. The 30 collision-free runs are closed-loop D1–D6 only; open-loop S2 is a separate colliding baseline.</div></main>${footer()}`;
  try {
    const runs = await api("/api/experiments");
    const a = $("#experiment-a"); const b = $("#experiment-b");
    a.innerHTML = runs.map(experimentOption).join(""); b.innerHTML = runs.map(experimentOption).join("");
    const defaultA = runs.find((r) => r.variant === "full_system_native" && r.scenario_id === "D5_emergency_braking" && r.seed === 105);
    const defaultB = runs.find((r) => r.variant === "safety_disabled_sim_only" && r.scenario_id === "D5_emergency_braking" && r.seed === 105);
    if (defaultA) a.value = defaultA.id; if (defaultB) b.value = defaultB.id;
    $("#experiment-rows").innerHTML = runs.map((r) => `<tr><td>${safe(r.scenario_id)}</td><td>${r.seed}</td><td>${safe(r.evaluation_mode)}</td><td>${safe(r.variant)}</td><td>${safe(r.actual_execution_provenance.actual_execution_mode)}</td><td>${metric(r.metrics.collision_count, 1)}</td><td>${metric(r.metrics.min_ego_gt_clearance_m, 2, " m")}</td><td><a href="${withBase("/simulator?id=" + encodeURIComponent(r.id))}">Replay</a></td></tr>`).join("");
    const showCompare = () => {
      const left = runs.find((r) => r.id === a.value); const right = runs.find((r) => r.id === b.value);
      if (!left || !right) return;
      const keys = ["collision_count", "collision_frames", "collision_episodes", "min_ego_gt_clearance_m", "min_ttc_s", "route_completion", "pos_rmse_m", "track_completeness", "ade_m", "fde_m", "safety_interventions", "wall_time_s"];
      $("#compare-output").innerHTML = [left, right].map((r, i) => `<article class="metric-card"><span>${i ? "COMPARISON RUN" : "SELECTED RUN"} · ${safe(r.scenario_id)} · seed ${r.seed} · ${safe(r.evaluation_mode)}</span><strong>${safe(r.actual_execution_provenance.actual_execution_mode)}</strong><small>${safe(r.variant)} · ${safe(r.config_hash.slice(0, 14))}…</small><table class="scenario-table comparison"><tbody>${keys.map((k) => `<tr><td>${safe(k)}</td><td>${experimentMetric(r, k)}</td></tr>`).join("")}</tbody></table><a class="button-secondary" href="${withBase("/simulator?id=" + encodeURIComponent(r.id))}">Replay this run</a></article>`).join("");
    };
    $("#compare-button").addEventListener("click", showCompare);
    showCompare();
  } catch (error) { $("#experiment-rows").innerHTML = `<tr><td colspan="8">${safe(error.message)}</td></tr>`; }
}

function methodPage() {
  const methods = [
    ["Replay transport", "Read-only local HTTP endpoints expose experiment records, resolved config and timestamped run-log frames. No Convex or cloud service is called."],
    ["Rendering", "A high-DPI Canvas view draws recorded simulation entities, raw sensor returns, tracks, logged predictions, selected planner trajectory and optional uncertainty."],
    ["Time alignment", "The playhead is measured in simulation seconds. Position interpolation uses adjacent saved frame timestamps. Risk, predictions and decisions remain attached to a saved frame; no new subsystem output is generated."],
    ["Data contract", "`web/server.py` adapts evaluation_record.json, config.resolved.json and run_log.jsonl to a compact frontend replay payload. Missing fields remain absent."],
    ["Error handling", "Missing artifacts return explicit HTTP errors; UI controls show loading and error states. The replay cache is limited to three runs."],
    ["Limitations", "No live simulation transport is connected. Traffic lights, signs, intersection infrastructure and new road users are not fabricated. Sensor data is synthetic and semantic labels derive from simulation truth."],
  ];
  $("#app").innerHTML = `${header("method")}<main class="section"><div class="section-heading"><div><div class="eyebrow">Frontend architecture</div><h2>Presentation follows the recorded system.</h2></div><p>The browser visualizes outputs. Python remains the source of truth for simulation, autonomy decisions and evaluation metrics.</p></div><div class="method-grid">${methods.map(([title, body]) => `<article class="method-card"><h3>${safe(title)}</h3><p>${safe(body)}</p></article>`).join("")}</div><div class="research-warning">Current mode: recorded simulation replay. A live simulation is not available. Open-loop runs do not show active prediction, risk, planning, control or safety outputs.</div><div class="hero-actions"><a class="button-primary" href="${withBase("/simulator")}">Open the replay</a><a class="button-secondary" href="${withBase("/experiments")}">Inspect experiment data</a></div></main>${footer()}`;
}

async function boot() {
  const path = location.pathname.slice(BASE_PATH.length) || "/";
  if (path.startsWith("/simulator")) await simulator();
  else if (path.startsWith("/experiments")) await experimentsPage();
  else if (path.startsWith("/method")) methodPage();
  else await landing();
}

boot().catch((error) => { $("#app").innerHTML = `${header()}<main class="section"><div class="error-state">${safe(error.message)}</div></main>`; });
