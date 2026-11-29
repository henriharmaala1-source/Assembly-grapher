"use strict";

const $ = (s) => document.querySelector(s);
const $$ = (s) => Array.from(document.querySelectorAll(s));
const fmtPct = (v, d = 1) => (v == null ? "–" : (v * 100).toFixed(d) + "%");
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

const S = {
  meta: null, summary: null, history: {}, agents: null, events: [],
  edges: [], adj: new Map(), edgesVersion: -1, netVersion: 0, edgesLoading: false,
  colorMode: "party", view: { scale: 1, ox: 0, oy: 0 }, hover: -1, selected: -1,
  charts: {}, ws: null, dirty: true, wealthRef: 100,
};

async function api(path, body) {
  const opts = body === undefined ? {} : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) };
  const r = await fetch(path, opts);
  if (!r.ok) throw new Error(`${path}: ${r.status}`);
  return r.json();
}

// ------------------------------------------------------------------ websocket
function connect() {
  const ws = new WebSocket(`ws://${location.host}/ws`);
  S.ws = ws;
  ws.onopen = () => setBanner(null);
  ws.onmessage = (ev) => {
    const msg = JSON.parse(ev.data);
    if (msg.type === "init") onInit(msg); else onTick(msg);
  };
  ws.onclose = () => {
    setBanner("Disconnected from the simulation server — retrying…");
    setTimeout(connect, 1500);
  };
}

function setBanner(text) {
  const b = $("#banner");
  if (!text) { b.classList.add("hidden"); return; }
  b.textContent = text; b.classList.remove("hidden");
}

function onInit(msg) {
  S.history = msg.history;
  S.events = msg.events.slice();
  applyState(msg);
  buildCharts();
  renderNews(true);
}

function onTick(msg) {
  const len = (S.history.month || []).length;
  const start = msg.history_start;
  for (const [k, vals] of Object.entries(msg.history)) {
    if (!S.history[k]) S.history[k] = new Array(start).fill(null);
    const col = S.history[k];
    for (let i = 0; i < vals.length; i++) {
      const idx = start + i;
      if (idx < col.length) col[idx] = vals[i]; else col.push(vals[i]);
    }
  }
  const lastId = S.events.length ? S.events[S.events.length - 1].id : 0;
  const fresh = msg.events.filter((e) => e.id > lastId);
  if (fresh.length) { S.events.push(...fresh); if (S.events.length > 400) S.events.splice(0, S.events.length - 400); }
  applyState(msg);
  appendCharts(Math.min(len, start));
  if (fresh.length) renderNews(false);
}

function applyState(msg) {
  S.summary = msg.summary;
  S.agents = msg.agents;
  S.netVersion = msg.net_version;
  const w = S.agents.wealth.filter((v) => v > 0).sort((a, b) => a - b);
  S.wealthRef = w.length ? w[Math.floor(w.length * 0.9)] || 1 : 1;
  renderHeader(msg.runner);
  renderKpis();
  renderParliament();
  renderModifiers();
  renderPolicy();
  renderLegend();
  if (S.selected >= 0 && !$("#tab-agent").classList.contains("hidden")) loadAgent(S.selected, true);
  if (needEdges()) loadEdges();
  S.dirty = true;
}

// ------------------------------------------------------------------ header & KPIs
function renderHeader(runner) {
  const s = S.summary;
  $("#country").textContent = s.country;
  $("#date").textContent = s.date;
  $("#btnPlay").classList.toggle("primary", !runner.running);
  $("#btnPause").classList.toggle("primary", runner.running);
  $("#mpt").value = String(runner.months_per_tick);
  if (document.activeElement !== $("#speed")) $("#speed").value = msToSlider(runner.interval_ms);
  $("#speedLbl").textContent = `${runner.interval_ms} ms`;
  $("#tickPill").textContent = `seed ${s.seed} · ${runner.last_tick_ms} ms/tick`;
  const llm = $("#llmPill");
  llm.textContent = runner.llm.enabled ? `LLM: ${runner.llm.status}` : "LLM: off (phase 2)";
  llm.className = "pill" + (runner.llm.enabled ? " ok" : "");
  if (runner.errors && runner.errors.length) setBanner("Simulation error: " + runner.errors[runner.errors.length - 1]);
}

const sliderToMs = (v) => Math.round(2000 * Math.pow(25 / 2000, v / 100));
const msToSlider = (ms) => Math.round(100 * Math.log(ms / 2000) / Math.log(25 / 2000));

function renderKpis() {
  const s = S.summary, e = s.econ;
  const cls = (v, good, bad, invert) => {
    if (invert) return v <= good ? "good" : v >= bad ? "bad" : "";
    return v >= good ? "good" : v <= bad ? "bad" : "";
  };
  const k = [
    ["Population", s.population.toLocaleString(), ""],
    ["GDP growth", fmtPct(e.growth), cls(e.growth, 0.02, 0)],
    ["Unemployment", fmtPct(e.unemployment), cls(e.unemployment, 0.05, 0.1, true)],
    ["Inflation", fmtPct(e.inflation), cls(Math.abs(e.inflation - 0.02), 0.01, 0.04, true)],
    ["Approval", fmtPct(s.politics.approval, 0), cls(s.politics.approval, 0.55, 0.4)],
    ["Gini (income)", e.gini_income.toFixed(2), cls(e.gini_income, 0.28, 0.38, true)],
    ["Debt / GDP", fmtPct(e.debt_ratio, 0), cls(e.debt_ratio, 0.6, 1.0, true)],
    ["Polarization", s.metrics.dispersion.toFixed(2), s.metrics.dispersion < 0.2 ? "warn" : ""],
    ["Policy rate", fmtPct(e.policy_rate), ""],
    ["Crime index", e.crime.toFixed(2), cls(e.crime, 0.9, 1.3, true)],
  ];
  $("#kpis").innerHTML = k.map(([l, v, c]) => `<div class="kpi"><div class="lbl">${l}</div><div class="val ${c}">${v}</div></div>`).join("");
}

function renderParliament() {
  const p = S.summary.politics, parties = p.parties;
  const total = parties.reduce((a, b) => a + b.seats, 0) || 1;
  $("#parliament").innerHTML = parties.filter((x) => x.seats > 0).map((x) => {
    const i = parties.indexOf(x);
    return `<div class="${p.coalition.includes(i) ? "gov" : ""}" style="width:${(x.seats / total) * 100}%;background:${x.color}" title="${x.name}: ${x.seats} seats (${fmtPct(x.vote_share)})">${x.short} ${x.seats}</div>`;
  }).join("");
  const gov = p.coalition.map((i) => parties[i].short).join(" + ");
  const seats = p.coalition.reduce((a, i) => a + parties[i].seats, 0);
  const monthsLeft = p.next_election - S.summary.month;
  $("#govLine").innerHTML = `Government: <b>${gov}</b> (${seats}/${total} seats), led by <b>${parties[p.pm]?.name ?? "–"}</b>` +
    (p.consolidation > 0.05 ? ` · <span style="color:var(--warn)">austerity ${Math.round(p.consolidation * 100)}%</span>` : "");
  $("#nextElection").textContent = `next election in ${Math.floor(monthsLeft / 12)}y ${monthsLeft % 12}m`;
}

// ------------------------------------------------------------------ charts
const CHARTS = [
  { id: "gdp", title: "Real GDP per capita", series: [["gdp_per_capita", "GDP / capita", "#4cc9f0"]] },
  { id: "labour", title: "Unemployment & inflation", pct: true, series: [["unemployment", "Unemployment", "#f72585"], ["inflation", "Inflation", "#ffb703"], ["policy_rate", "Policy rate", "#8d99ae"]] },
  { id: "ineq", title: "Inequality (Gini)", series: [["gini_income", "Income", "#e9c46a"], ["gini_wealth", "Wealth", "#f4a261"]] },
  { id: "appr", title: "Approval & social trust", pct: true, series: [["approval", "Gov. approval", "#90be6d"], ["social_trust", "Social trust", "#43aa8b"]] },
  { id: "votes", title: "Party vote intention", pct: true, parties: true },
  { id: "polar", title: "Polarization", series: [["dispersion", "Opinion dispersion", "#c77dff"], ["bimodality", "Bimodality (>0.555 = two camps)", "#7b2cbf"]], threshold: 0.555 },
  { id: "fiscal", title: "Public finances (% of GDP)", pct: true, series: [["debt_ratio", "Debt", "#e76f51"], ["balance_ratio", "Budget balance", "#2a9d8f"]] },
  { id: "soc", title: "Population & crime", series: [["population", "Population", "#adb5bd"], ["crime", "Crime index", "#ef476f", "y1"]] },
];

function chartSeries(def) {
  if (!def.parties) return def.series;
  return S.summary.politics.parties.map((p) => [`poll_${p.short}`, p.short, p.color]);
}

function points(key, from = 0) {
  const xs = S.history.year || [], ys = S.history[key] || [];
  const out = [];
  for (let i = from; i < xs.length; i++) if (ys[i] != null) out.push({ x: xs[i], y: ys[i] });
  return out;
}

function buildCharts() {
  const box = $("#charts");
  Object.values(S.charts).forEach((c) => c.chart.destroy());
  S.charts = {};
  box.innerHTML = CHARTS.map((d) => `<div class="card chart-card"><h3>${d.title}</h3><div class="chart-box"><canvas id="ch-${d.id}"></canvas></div></div>`).join("");
  Chart.defaults.color = "#8b93a5";
  Chart.defaults.borderColor = "#232a37";
  Chart.defaults.font.size = 10;
  for (const d of CHARTS) {
    const series = chartSeries(d);
    const datasets = series.map(([key, label, color, axis]) => ({
      key, label, data: points(key), borderColor: color, backgroundColor: color, borderWidth: 1.6,
      pointRadius: 0, tension: 0.15, yAxisID: axis || "y",
    }));
    if (d.threshold) datasets.push({ key: null, label: "threshold", data: [], borderColor: "#7b2cbf55", borderDash: [4, 4], borderWidth: 1, pointRadius: 0, threshold: d.threshold });
    const scales = {
      x: { type: "linear", ticks: { maxTicksLimit: 6, callback: (v) => Math.floor(v) } },
      y: { ticks: { maxTicksLimit: 5, callback: d.pct ? (v) => (v * 100).toFixed(0) + "%" : undefined } },
    };
    if (series.some((s) => s[3] === "y1")) scales.y1 = { position: "right", grid: { drawOnChartArea: false }, ticks: { maxTicksLimit: 5 } };
    const chart = new Chart($(`#ch-${d.id}`), {
      type: "line",
      data: { datasets },
      options: {
        animation: false, parsing: false, normalized: true, responsive: true, maintainAspectRatio: false,
        interaction: { mode: "nearest", axis: "x", intersect: false },
        plugins: {
          legend: { labels: { boxWidth: 8, boxHeight: 8, filter: (i) => i.text !== "threshold" } },
          decimation: { enabled: true, algorithm: "lttb", samples: 300 },
          tooltip: { callbacks: { label: (c) => `${c.dataset.label}: ${d.pct ? (c.parsed.y * 100).toFixed(1) + "%" : c.parsed.y.toFixed(2)}` } },
        },
        scales,
      },
    });
    S.charts[d.id] = { chart, def: d };
    updateThreshold(S.charts[d.id]);
  }
}

function updateThreshold(c) {
  const t = c.chart.data.datasets.find((ds) => ds.threshold);
  if (!t) return;
  const xs = S.history.year || [];
  t.data = xs.length ? [{ x: xs[0], y: t.threshold }, { x: xs[xs.length - 1], y: t.threshold }] : [];
}

function appendCharts(from) {
  for (const c of Object.values(S.charts)) {
    for (const ds of c.chart.data.datasets) {
      if (!ds.key) continue;
      // keep the raw array; Chart.js decimation works on a copy
      const fresh = points(ds.key, from);
      const keep = ds.data.filter((p) => p.x < (S.history.year[from] ?? Infinity));
      ds.data = keep.concat(fresh);
    }
    updateThreshold(c);
    c.chart.update("none");
  }
}

// ------------------------------------------------------------------ map
const canvas = $("#map");
const ctx = canvas.getContext("2d");
const STATUS_COLORS = ["#6c757d", "#b388ff", "#3ccf8e", "#ff5d6c", "#8d99ae"];

function resizeCanvas() {
  const r = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(r.width * dpr);
  canvas.height = Math.round(r.height * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  S.dirty = true;
}
new ResizeObserver(resizeCanvas).observe($("#mapWrap"));

function cssSize() { const r = canvas.getBoundingClientRect(); return [r.width, r.height]; }
function toScreen(x, y) {
  const [W, H] = cssSize(), v = S.view;
  return [x * W * v.scale + v.ox, y * H * v.scale + v.oy];
}
function toWorld(sx, sy) {
  const [W, H] = cssSize(), v = S.view;
  return [(sx - v.ox) / (W * v.scale), (sy - v.oy) / (H * v.scale)];
}

function lerpColor(t) {
  t = clamp(t, 0, 1);
  const a = [255, 93, 108], m = [255, 214, 102], b = [60, 207, 142];
  const [c0, c1, u] = t < 0.5 ? [a, m, t * 2] : [m, b, (t - 0.5) * 2];
  return `rgb(${c0.map((c, i) => Math.round(c + (c1[i] - c) * u)).join(",")})`;
}

function agentColor(i) {
  const A = S.agents, mode = S.colorMode;
  if (mode === "party") {
    const p = A.party[i];
    return p >= 0 && A.age[i] >= 18 ? S.summary.politics.parties[p].color : "#4a5263";
  }
  if (mode === "ideology") {
    const econ = A.econ[i], soc = A.social[i];
    const hue = econ >= 0 ? 355 : 215;
    const sat = 25 + Math.min(Math.abs(econ), 1) * 70;
    const light = 38 + (soc + 1) * 17;
    return `hsl(${hue},${sat}%,${light}%)`;
  }
  if (mode === "status") return STATUS_COLORS[A.status[i]];
  if (mode === "trust") return lerpColor(A.trust[i]);
  return lerpColor(A.sat[i]);
}

function draw() {
  requestAnimationFrame(draw);
  if (!S.dirty || !S.agents || !S.meta) return;
  S.dirty = false;
  const [W, H] = cssSize();
  ctx.clearRect(0, 0, W, H);
  const sc = S.view.scale;
  // regions
  for (const r of S.meta.regions) {
    const [cx, cy] = toScreen(r.x, r.y);
    const rx = r.r * W * sc * 1.12, ry = r.r * 1.35 * H * sc * 1.12;
    const g = ctx.createRadialGradient(cx, cy, 0, cx, cy, Math.max(rx, ry));
    g.addColorStop(0, `rgba(90,169,255,${0.05 + r.urban * 0.08})`);
    g.addColorStop(1, "rgba(90,169,255,0.015)");
    ctx.fillStyle = g;
    ctx.strokeStyle = "rgba(90,169,255,0.25)";
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.ellipse(cx, cy, rx, ry, 0, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    ctx.fillStyle = "rgba(200,210,230,0.75)";
    ctx.font = "600 12px Segoe UI, system-ui, sans-serif";
    ctx.textAlign = "center";
    ctx.fillText(r.name, cx, cy - ry - 6);
  }
  const A = S.agents, n = A.id.length;
  const pos = new Array(n);
  for (let i = 0; i < n; i++) pos[i] = toScreen(A.x[i], A.y[i]);
  const indexOf = S.idIndex = new Map();
  for (let i = 0; i < n; i++) indexOf.set(A.id[i], i);

  // links
  const showAll = $("#showLinks").checked || sc > 2.2;
  if (showAll && S.edges.length) {
    ctx.strokeStyle = sc > 2.2 ? "rgba(150,170,200,0.16)" : "rgba(150,170,200,0.07)";
    ctx.lineWidth = 0.7;
    ctx.beginPath();
    for (const [a, b] of S.edges) {
      const ia = indexOf.get(a), ib = indexOf.get(b);
      if (ia === undefined || ib === undefined) continue;
      ctx.moveTo(pos[ia][0], pos[ia][1]); ctx.lineTo(pos[ib][0], pos[ib][1]);
    }
    ctx.stroke();
  }
  for (const focus of [S.hover, S.selected]) {
    if (focus < 0 || !S.adj.has(focus) || !indexOf.has(focus)) continue;
    const p0 = pos[indexOf.get(focus)];
    ctx.strokeStyle = focus === S.selected ? "rgba(255,181,71,0.8)" : "rgba(255,255,255,0.6)";
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    for (const j of S.adj.get(focus)) {
      const ij = indexOf.get(j);
      if (ij === undefined) continue;
      ctx.moveTo(p0[0], p0[1]); ctx.lineTo(pos[ij][0], pos[ij][1]);
    }
    ctx.stroke();
  }

  // agents
  const zoomR = Math.pow(sc, 0.5);
  for (let i = 0; i < n; i++) {
    const child = A.age[i] < 18;
    const w = Math.max(A.wealth[i], 0);
    const r = child ? 1.3 * zoomR : clamp(1.6 + 3.2 * Math.sqrt(w / S.wealthRef), 1.6, 7) * zoomR;
    ctx.globalAlpha = child ? 0.45 : 0.9;
    ctx.fillStyle = agentColor(i);
    ctx.beginPath(); ctx.arc(pos[i][0], pos[i][1], r, 0, Math.PI * 2); ctx.fill();
    if (A.id[i] === S.selected || A.id[i] === S.hover) {
      ctx.globalAlpha = 1;
      ctx.strokeStyle = A.id[i] === S.selected ? "#ffb547" : "#fff";
      ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(pos[i][0], pos[i][1], r + 3, 0, Math.PI * 2); ctx.stroke();
    }
  }
  ctx.globalAlpha = 1;
  S.screenPos = pos;
}
requestAnimationFrame(draw);

function pick(sx, sy) {
  if (!S.screenPos) return -1;
  let best = -1, bd = 81;
  for (let i = 0; i < S.screenPos.length; i++) {
    const dx = S.screenPos[i][0] - sx, dy = S.screenPos[i][1] - sy, d = dx * dx + dy * dy;
    if (d < bd) { bd = d; best = i; }
  }
  return best;
}

let drag = null;
canvas.addEventListener("mousedown", (e) => { drag = { x: e.offsetX, y: e.offsetY, ox: S.view.ox, oy: S.view.oy, moved: false }; });
window.addEventListener("mouseup", (e) => {
  if (drag && !drag.moved && e.target === canvas) {
    const i = pick(e.offsetX, e.offsetY);
    if (i >= 0) selectAgent(S.agents.id[i]);
  }
  drag = null; canvas.classList.remove("dragging");
});
canvas.addEventListener("mousemove", (e) => {
  if (drag) {
    const dx = e.offsetX - drag.x, dy = e.offsetY - drag.y;
    if (Math.abs(dx) + Math.abs(dy) > 3) { drag.moved = true; canvas.classList.add("dragging"); }
    S.view.ox = drag.ox + dx; S.view.oy = drag.oy + dy; S.dirty = true;
    return;
  }
  const i = pick(e.offsetX, e.offsetY);
  const tip = $("#tooltip");
  const newHover = i >= 0 ? S.agents.id[i] : -1;
  if (newHover !== S.hover) { S.hover = newHover; S.dirty = true; if (newHover >= 0 && !S.adj.size) loadEdges(); }
  if (i < 0) { tip.classList.add("hidden"); return; }
  const A = S.agents, p = A.party[i];
  const party = p >= 0 && A.age[i] >= 18 ? S.summary.politics.parties[p].short : "–";
  tip.innerHTML = `#${A.id[i]} · ${A.age[i].toFixed(0)}y · ${S.meta.status_names[A.status[i]]} · ${party}<br>wealth ${A.wealth[i].toFixed(0)}k · trust ${(A.trust[i] * 100).toFixed(0)}%`;
  tip.style.left = Math.min(e.offsetX + 12, canvas.clientWidth - 170) + "px";
  tip.style.top = e.offsetY + 12 + "px";
  tip.classList.remove("hidden");
});
canvas.addEventListener("mouseleave", () => { $("#tooltip").classList.add("hidden"); S.hover = -1; S.dirty = true; });
canvas.addEventListener("wheel", (e) => {
  e.preventDefault();
  const f = e.deltaY < 0 ? 1.15 : 1 / 1.15;
  const ns = clamp(S.view.scale * f, 0.6, 12);
  const k = ns / S.view.scale;
  S.view.ox = e.offsetX - (e.offsetX - S.view.ox) * k;
  S.view.oy = e.offsetY - (e.offsetY - S.view.oy) * k;
  S.view.scale = ns; S.dirty = true;
  if (needEdges()) loadEdges();
}, { passive: false });
canvas.addEventListener("dblclick", () => { S.view = { scale: 1, ox: 0, oy: 0 }; S.dirty = true; });

function needEdges() {
  return S.edgesVersion !== S.netVersion && ($("#showLinks").checked || S.view.scale > 2.2 || S.selected >= 0 || S.hover >= 0);
}
async function loadEdges() {
  if (S.edgesLoading) return;
  S.edgesLoading = true;
  try {
    const r = await api("/api/edges");
    S.edges = r.edges; S.edgesVersion = r.version;
    S.adj = new Map();
    for (const [a, b] of r.edges) {
      if (!S.adj.has(a)) S.adj.set(a, []); if (!S.adj.has(b)) S.adj.set(b, []);
      S.adj.get(a).push(b); S.adj.get(b).push(a);
    }
    S.dirty = true;
  } finally { S.edgesLoading = false; }
}

function renderLegend() {
  const L = $("#legend"), m = S.colorMode;
  if (m === "party") {
    L.innerHTML = S.summary.politics.parties.map((p) => `<span><i class="sw" style="background:${p.color}"></i>${p.name} (${fmtPct(p.poll, 0)})</span>`).join("") +
      `<span><i class="sw" style="background:#4a5263"></i>children / no party</span><span>· size = wealth</span>`;
  } else if (m === "ideology") {
    L.innerHTML = `<span><i class="sw" style="background:hsl(215,90%,45%)"></i>market / right</span><span><i class="sw" style="background:hsl(355,90%,45%)"></i>redistributive / left</span><span>lighter = progressive, darker = traditional</span>`;
  } else if (m === "status") {
    L.innerHTML = S.meta.status_names.map((n, i) => `<span><i class="sw" style="background:${STATUS_COLORS[i]}"></i>${n}</span>`).join("");
  } else {
    L.innerHTML = `<span>low</span><i class="grad" style="background:linear-gradient(90deg,#ff5d6c,#ffd666,#3ccf8e)"></i><span>high ${m === "trust" ? "trust in government" : "satisfaction"}</span>`;
  }
}

// ------------------------------------------------------------------ modifiers
function renderShockCatalog() {
  const regions = S.meta.regions.map((r, i) => `<option value="${i}">${r.name}</option>`).join("");
  $("#shockCatalog").innerHTML = S.meta.shocks.map((s) => `
    <div class="shock" data-kind="${s.kind}">
      <div class="title"><span class="ic">${s.icon}</span>${s.label}</div>
      <div class="desc">${s.desc}</div>
      <div class="row">strength <input type="range" min="0.25" max="3" step="0.25" value="1" class="int"><span class="intv">1.0×</span></div>
      <div class="row">months <input type="number" min="1" max="240" value="${s.duration}" class="dur">
        ${s.kind === "disaster" ? `<select class="reg"><option value="-1">random region</option>${regions}</select>` : ""}</div>
      <button class="go">Trigger</button>
    </div>`).join("");
  for (const card of $$("#shockCatalog .shock")) {
    const int = card.querySelector(".int");
    int.addEventListener("input", () => { card.querySelector(".intv").textContent = (+int.value).toFixed(2).replace(/0$/, "") + "×"; });
    card.querySelector(".go").addEventListener("click", async () => {
      const body = { kind: card.dataset.kind, intensity: +int.value, duration: +card.querySelector(".dur").value };
      const reg = card.querySelector(".reg");
      if (reg) body.region = +reg.value;
      await api("/api/shock", body);
    });
  }
}

const MOD_LABELS = {
  confidence: ["Business confidence", "x"], foreign_demand: ["Export demand", "x"], productivity: ["Productivity", "x"],
  inflation: ["Inflation", "+pp"], mortality: ["Mortality", "x"], mortality_old: ["Elderly deaths", "+p"],
  mortality_young_men: ["Military deaths", "+p"], gov_spending: ["Emergency spending", "+gdp"], immigration: ["Immigration", "x"],
  emigration: ["Emigration", "x"], tech_growth: ["Tech growth", "+pp"], approval: ["Gov. approval", "+z"], crime: ["Crime", "+"],
};

function renderModifiers() {
  const sh = S.summary.shocks;
  if (!sh) return;
  const ul = $("#activeShocks");
  ul.innerHTML = sh.active.length ? sh.active.map((s) => `
    <li><span>${s.icon}</span><span><b>${s.label}</b>${s.region ? " · " + s.region : ""} <span class="meta">${(s.intensity).toFixed(2).replace(/0$/, "")}× · ${s.remaining} mo left${s.random ? " · random" : ""}</span></span>
      <button data-id="${s.id}" title="End now">✕</button>
      <div class="bar"><i style="width:${(s.strength / Math.max(s.intensity, 0.01)) * 100}%"></i></div></li>`).join("")
    : `<li class="empty">No active modifiers. Inject one below${sh.random ? " or wait for a random event" : ""}.</li>`;
  ul.querySelectorAll("button[data-id]").forEach((b) => b.addEventListener("click", () => api("/api/shock/cancel", { id: +b.dataset.id })));
  if (document.activeElement !== $("#randomShocks")) $("#randomShocks").checked = sh.random;
  if (document.activeElement !== $("#shockFreq")) { $("#shockFreq").value = sh.frequency; $("#shockFreqLbl").textContent = sh.frequency + "×"; }
  const chips = [];
  for (const [k, [label, kind]] of Object.entries(MOD_LABELS)) {
    const v = sh.mods[k];
    if (v == null) continue;
    let txt = null, good = false;
    if (kind === "x" && Math.abs(v - 1) > 0.005) { txt = `${label} ×${v.toFixed(2)}`; good = (v > 1) !== ["mortality", "emigration"].includes(k); }
    if (kind !== "x" && Math.abs(v) > 0.0005) {
      txt = kind === "+pp" ? `${label} ${v > 0 ? "+" : ""}${(v * 100).toFixed(1)}pp` : kind === "+gdp" ? `${label} +${(v * 100).toFixed(1)}% GDP`
        : kind === "+p" ? `${label} +${(v * 100).toFixed(1)}%/yr` : `${label} ${v > 0 ? "+" : ""}${v.toFixed(2)}`;
      good = (v > 0) === ["tech_growth", "approval"].includes(k);
    }
    if (txt) chips.push(`<span class="${good ? "pos" : "neg"}">${txt}</span>`);
  }
  $("#modSummary").innerHTML = chips.join("");
}

$("#randomShocks").addEventListener("change", (e) => api("/api/shocks/random", { enabled: e.target.checked }));
$("#shockFreq").addEventListener("input", (e) => { $("#shockFreqLbl").textContent = e.target.value + "×"; });
$("#shockFreq").addEventListener("change", (e) => api("/api/shocks/random", { frequency: +e.target.value }));

// ------------------------------------------------------------------ policy
function leverFmt(meta, v) { return meta.unit === "%" ? (v * 100).toFixed(meta.step < 0.01 ? 2 : 1) + "%" : v.toFixed(1); }

function buildPolicy() {
  $("#policyList").innerHTML = Object.entries(S.meta.levers).map(([k, m]) => `
    <div class="lever" data-k="${k}"><label>${m.label}</label><span class="v"></span>
      <input type="range" min="${m.lo}" max="${m.hi}" step="${m.step}"></div>`).join("");
  for (const row of $$("#policyList .lever")) {
    const k = row.dataset.k, m = S.meta.levers[k], inp = row.querySelector("input");
    inp.addEventListener("input", () => { row.querySelector(".v").textContent = leverFmt(m, +inp.value); });
    inp.addEventListener("change", () => api("/api/policy", { [k]: +inp.value }));
  }
}

function renderPolicy() {
  if (!S.meta || !$("#policyList").children.length) return;
  const pol = S.summary.policy, manual = S.summary.politics.manual;
  for (const row of $$("#policyList .lever")) {
    const k = row.dataset.k, m = S.meta.levers[k], inp = row.querySelector("input");
    row.classList.toggle("manual", manual.includes(k));
    if (document.activeElement !== inp) { inp.value = pol[k]; row.querySelector(".v").textContent = leverFmt(m, pol[k]); }
  }
}
$("#btnRelease").addEventListener("click", () => api("/api/policy/release", {}));

// ------------------------------------------------------------------ news
function renderNews(full) {
  const f = $("#newsFilter").value;
  const items = S.events.filter((e) => !f || e.kind === f).slice(-200).reverse();
  $("#news").innerHTML = items.map((e) => `<li><span class="d">${e.date}</span><span class="badge ${e.kind}">${e.kind}</span>${escapeHtml(e.text)}</li>`).join("");
}
$("#newsFilter").addEventListener("change", () => renderNews(true));
function escapeHtml(s) { return s.replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c])); }

// ------------------------------------------------------------------ inspector
function selectAgent(id) {
  S.selected = id; S.dirty = true;
  showTab("agent");
  loadAgent(id, false);
  if (S.edgesVersion !== S.netVersion) loadEdges();
}

async function loadAgent(id, quiet) {
  let a;
  try { a = await api(`/api/agent/${id}`); } catch { if (!quiet) $("#tab-agent").innerHTML = "<p class='muted'>Agent not found.</p>"; return; }
  if (S.selected !== id) return;
  const poles = S.meta.issue_poles;
  const rel = (r, label) => (r ? `<a data-id="${r.id}">${label}: ${r.name}${r.alive ? "" : " †"}</a>` : "");
  const issues = Object.entries(a.issues).map(([k, v]) => {
    const anc = a.anchor[k];
    return `<div class="issue"><div class="poles"><span>${poles[k][0]}</span><span>${k}${a.salience[k] > 1.3 ? " ★" : ""}</span><span>${poles[k][1]}</span></div>
      <div class="track">${anc !== undefined ? `<b style="left:${(anc + 1) * 50}%" title="self-interest pull"></b>` : ""}<i style="left:${(v + 1) * 50}%"></i></div></div>`;
  }).join("");
  const b5 = Object.entries(a.big5).map(([k, v]) => `<span>${k}</span><div class="t"><i style="width:${v * 100}%"></i></div>`).join("");
  const rows = [
    ["Status", a.alive ? `${a.status}${a.sector ? " · " + a.sector : ""}` : a.fate],
    ["Age / sex", `${a.age} · ${a.sex}`], ["Region", a.region + (a.immigrant ? " (immigrant)" : "")],
    ["Education", a.education], ["Wage (real, k/yr)", a.wage], ["Disposable income", a.income],
    ["Income percentile", Math.round(a.income_pct * 100)], ["Taxes paid", a.taxes], ["Benefits received", a.benefits],
    ["Wealth (real, k)", a.wealth], ["Health", a.health], ["Trust in government", a.trust], ["Satisfaction", a.satisfaction],
    ["Party (loyalty)", `${a.party ?? "–"} (${a.loyalty})`], ["Last vote", a.last_vote ?? "–"],
    ["Unemployed months", a.unemployed_months], ["Social ties", a.neighbors.length], ["Conversations", a.conversations],
  ];
  $("#tab-agent").innerHTML = `<div class="insp">
    <h2>${escapeHtml(a.name)} <span class="muted small">#${a.id}</span></h2>
    <div class="persona">${escapeHtml(a.persona)}</div>
    <table>${rows.map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join("")}</table>
    <h3>Positions <span class="muted small">(white = view, orange = self-interest pull, ★ = salient)</span></h3>${issues}
    <h3>Personality</h3><div class="b5">${b5}</div>
    <h3>Family</h3><div class="rel">${[rel(a.partner, "partner"), rel(a.mother, "mother"), rel(a.father, "father"), ...a.children.map((c) => rel(c, "child"))].filter(Boolean).join(" ") || "<span class='muted'>none</span>"}</div>
    <h3>Memory</h3><div class="muted">${a.memory ? escapeHtml(a.memory) : "Conversation memory arrives with the LLM layer (phase 2)."}</div>
  </div>`;
  $$("#tab-agent .rel a").forEach((el) => el.addEventListener("click", () => selectAgent(+el.dataset.id)));
}

function showTab(name) {
  $$(".tabs button").forEach((b) => b.classList.toggle("active", b.dataset.tab === name));
  $$(".tab").forEach((t) => t.classList.toggle("hidden", t.id !== `tab-${name}`));
}
$$(".tabs button").forEach((b) => b.addEventListener("click", () => showTab(b.dataset.tab)));

// ------------------------------------------------------------------ controls
$("#btnPlay").addEventListener("click", () => api("/api/control", { action: "play" }));
$("#btnPause").addEventListener("click", () => api("/api/control", { action: "pause" }));
$("#btnStep").addEventListener("click", () => api("/api/control", { action: "step" }));
$("#btnElection").addEventListener("click", () => api("/api/control", { action: "election" }));
$("#speed").addEventListener("input", (e) => { $("#speedLbl").textContent = sliderToMs(+e.target.value) + " ms"; });
$("#speed").addEventListener("change", (e) => api("/api/speed", { interval_ms: sliderToMs(+e.target.value) }));
$("#mpt").addEventListener("change", (e) => api("/api/speed", { months_per_tick: +e.target.value }));
$$("#colorMode button").forEach((b) => b.addEventListener("click", () => {
  S.colorMode = b.dataset.mode;
  $$("#colorMode button").forEach((x) => x.classList.toggle("active", x === b));
  renderLegend(); S.dirty = true;
}));
$("#showLinks").addEventListener("change", () => { if (needEdges()) loadEdges(); S.dirty = true; });

async function refreshSaves() {
  const list = await api("/api/saves");
  $("#loadSel").innerHTML = `<option value="">Load…</option>` + list.map((s) => `<option value="${s.name}">${s.name} (${s.modified})</option>`).join("");
}
$("#btnSave").addEventListener("click", async () => {
  const name = prompt("Save name:", `${S.summary.country}_${S.summary.date.replace(" ", "_")}`);
  if (name === null) return;
  await api("/api/save", { name });
  refreshSaves();
});
$("#loadSel").addEventListener("change", async (e) => {
  if (!e.target.value) return;
  await api("/api/load", { name: e.target.value });
  e.target.value = "";
});
$("#loadSel").addEventListener("focus", refreshSaves);
$("#btnReset").addEventListener("click", () => { $("#resetPop").value = S.summary.population; $("#resetDlg").showModal(); });
$("#resetDlg").addEventListener("close", async () => {
  if ($("#resetDlg").returnValue !== "ok") return;
  S.selected = -1; S.edgesVersion = -1;
  await api("/api/reset", { population: +$("#resetPop").value, seed: $("#resetSeed").value });
});
window.addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
  if (e.code === "Space") { e.preventDefault(); api("/api/control", { action: $("#btnPause").classList.contains("primary") ? "pause" : "play" }); }
  if (e.code === "ArrowRight") api("/api/control", { action: "step" });
});

// ------------------------------------------------------------------ boot
(async function boot() {
  S.meta = await api("/api/meta");
  renderShockCatalog();
  buildPolicy();
  refreshSaves();
  connect();
})();
