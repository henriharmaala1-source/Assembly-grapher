"use strict";

const $ = (s) => document.querySelector(s);
const $$ = (s) => Array.from(document.querySelectorAll(s));
const fmtPct = (v, d = 1) => (v == null ? "–" : (v * 100).toFixed(d) + "%");
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

const S = {
  meta: null, summary: null, history: {}, agents: null, events: [],
  edges: [], adj: new Map(), edgesVersion: -1, netVersion: 0, edgesLoading: false,
  colorMode: "party", view: { scale: 1, ox: 0, oy: 0 }, hover: -1, selected: -1,
  charts: {}, ws: null, dirty: true, wealthRef: 100, chartPage: "econ", trendKey: "green_living",
};
const TREND_COLORS = ["#3aa655", "#4cc9f0", "#b5838d", "#f4a261", "#ffd166", "#9d4edd", "#e63946", "#a68a64", "#ff70a6", "#06d6a0", "#90be6d",
  "#f15bb5", "#00bbf9", "#fee440", "#00f5d4", "#fb5607", "#8338ec"];
const trendColor = (key) => TREND_COLORS[Math.max(S.meta.trend_keys.indexOf(key), 0)];
const GEN_COLORS = ["#6c757d", "#adb5bd", "#e9c46a", "#f4a261", "#e76f51", "#c77dff", "#4cc9f0", "#06d6a0", "#ffd166", "#ff70a6"];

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
    if (msg.type === "init") onInit(msg);
    else if (msg.type === "status") renderHeader(msg.runner);
    else onTick(msg);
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
  S.talk = msg.talk || [];
  S.history = msg.history;
  S.events = msg.events.slice();
  applyState(msg);
  buildCharts();
  renderNews(true);
  ST.queue = [];
  ST.seen = { thought: -1, talk: -1, event: -1, diary: {}, speech: new Set() };
  stageFeed(true);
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
  if (msg.talk && msg.talk.length) {
    const seen = new Set(S.talk.map((c) => c.seq));
    for (const c of msg.talk) if (!seen.has(c.seq)) S.talk.push(c);
    if (S.talk.length > 200) S.talk.splice(0, S.talk.length - 200);
  }
  applyState(msg);
  appendCharts(Math.min(len, start));
  if (fresh.length) renderNews(false);
  stageFeed(false);
}

function applyState(msg) {
  S.summary = msg.summary;
  S.agents = msg.agents;
  S.netVersion = msg.net_version;
  const sortedW = S.agents.wealth.map((v, i) => [v, i]).sort((p, q) => p[0] - q[0]);
  S.wealthRank = new Array(sortedW.length);
  sortedW.forEach(([, i], r) => { S.wealthRank[i] = r / Math.max(sortedW.length - 1, 1); });
  const w = S.agents.wealth.filter((v) => v > 0).sort((a, b) => a - b);
  S.wealthRef = w.length ? w[Math.floor(w.length * 0.9)] || 1 : 1;
  renderHeader(msg.runner);
  renderKpis();
  renderParliament();
  renderModifiers();
  syncPartySelect();
  const nParties = S.summary.politics.parties.length;
  const nProducts = (S.summary.markets?.all_products || []).length;
  if (Object.keys(S.charts).length && ((S.nParties !== undefined && S.nParties !== nParties) ||
      (S.chartPage === "markets" && S.nProducts !== undefined && S.nProducts !== nProducts))) setTimeout(buildCharts, 0);
  S.nParties = nParties;
  S.nProducts = nProducts;
  renderMarkets();
  renderLives();
  renderFrontPage();
  renderTalk();
  renderPolitics();
  renderTrends();
  updateMovementForms();
  renderRegime();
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
  $("#speedLbl").textContent = fmtSpeed(runner.interval_ms);
  if (document.activeElement !== $("#pauseMajor")) $("#pauseMajor").checked = runner.pause_on_major;
  S.resumeAt = runner.resume_in != null ? Date.now() + runner.resume_in * 1000 : null;
  updatePauseLabel();
  $("#tickPill").textContent = `${runner.running ? "● RUN" : "■ PAUSE"} · seed ${s.seed} · ${runner.last_tick_ms} ms/tick`;
  $("#tickPill").className = "pill " + (runner.running ? "ok" : "warn");
  S.runner = runner;
  const llm = $("#llmPill"), L = runner.llm, roles = Object.values(L.roles);
  if (!L.enabled) { llm.textContent = "LLM: off (numbers only)"; llm.className = "pill"; }
  else {
    const states = roles.map((r) => r.state);
    const allOk = states.every((s) => s === "ok");
    const down = states.some((s) => s === "unreachable" || s === "error");
    llm.textContent = allOk ? `LLM: online · ${roles.reduce((a, r) => a + r.ok, 0)} calls` : down ? "LLM: unreachable — numbers only" : "LLM: starting…";
    llm.className = "pill " + (allOk ? "ok" : down ? "err" : "warn");
    llm.title = roles.map((r) => `${r.name}: ${r.state} ${r.message}`).join("\n") + (L.servers ? "\n" + L.servers : "");
  }
  if (S.meta) renderLlmStatus();
  const rg = s.regime, rp = $("#regimePill");
  rp.textContent = `${rg.label} · ${rg.index.toFixed(2)}${rg.elections_suspended ? " · no elections" : ""}`;
  rp.className = "pill " + (rg.index >= 0.75 ? "dem-full" : rg.index >= 0.55 ? "dem-flawed" : rg.index >= 0.35 ? "dem-hybrid" : "dem-auth");
  if (runner.errors && runner.errors.length) setBanner("Simulation error: " + runner.errors[runner.errors.length - 1]);
}

const sliderToMs = (v) => Math.round(4000 * Math.pow(50 / 4000, v / 100));
const msToSlider = (ms) => Math.round(100 * Math.log(ms / 4000) / Math.log(50 / 4000));
const fmtSpeed = (ms) => (ms >= 1000 ? (ms / 1000).toFixed(1) + " s" : ms + " ms") + " per tick";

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
const ECON_CHARTS = [
  { id: "keyfig", title: "Key figures", wide: true, html: "renderKeyFigures" },
  { id: "gdpidx", title: "Real GDP (index, start = 100) and GDP per person", series: [["gdp_index", "Real GDP index", "#4cc9f0"], ["gdp_per_capita", "GDP per person (k)", "#90be6d", "y1"]] },
  { id: "growth", title: "GDP growth (year on year)", pct: true, bar: true, series: [["growth", "Real GDP growth", "#4cc9f0"]] },
  { id: "comp", title: "What GDP is made of (share of spending)", pct: true, stacked: true, series: [["share_consumption", "Consumption", "#4cc9f0"], ["share_investment", "Investment", "#f4a261"], ["share_government", "Government", "#90be6d"], ["share_net_exports", "Net exports", "#c77dff"]] },
  { id: "sectors", title: "Jobs by sector", pct: true, stacked: true, sectors: true },
  { id: "labour", title: "Unemployment, inflation & interest rate", pct: true, series: [["unemployment", "Unemployment", "#f72585"], ["inflation", "Inflation", "#ffb703"], ["policy_rate", "Policy rate", "#8d99ae"]] },
  { id: "wages", title: "Real wages & productivity", series: [["avg_real_wage", "Average real wage (k/yr)", "#ffd166"], ["tech", "Productivity index", "#06d6a0", "y1"]] },
  { id: "ineq", title: "Inequality (Gini, 0 = equal)", series: [["gini_income", "Income", "#e9c46a"], ["gini_wealth", "Wealth", "#f4a261"]] },
  { id: "fiscal", title: "Public finances (% of GDP)", pct: true, series: [["debt_ratio", "Debt", "#e76f51"], ["balance_ratio", "Budget balance", "#2a9d8f"]] },
];
const POLITICS_CHARTS = [
  { id: "votes", title: "Party vote intention", pct: true, parties: true, wide: true },
  { id: "appr", title: "Approval & social trust", pct: true, series: [["approval", "Gov. approval", "#90be6d"], ["social_trust", "Social trust", "#43aa8b"]] },
  { id: "polar", title: "Polarization", series: [["dispersion", "Opinion dispersion", "#c77dff"], ["bimodality", "Bimodality (>0.555 = two camps)", "#7b2cbf"]], threshold: 0.555 },
  { id: "dem", title: "Democracy & corruption", pct: true, wide: true, series: [["democracy", "Democracy index", "#ffffff"], ["press_freedom", "Press", "#4cc9f0"], ["judicial_independence", "Courts", "#90be6d"], ["election_integrity", "Elections", "#ffd166"], ["civil_liberties", "Liberties", "#c77dff"], ["corruption", "Corruption", "#e63946"]] },
  { id: "soc", title: "Population & crime", series: [["population", "Population", "#adb5bd"], ["crime", "Crime index", "#ef476f", "y1"]] },
  { id: "protest", title: "Protest (share of adults on the streets)", pct: true, series: [["protest_size", "Protesters", "#e63946"]], bar: true },
  { id: "media", title: "Media audiences", pct: true, stacked: true, media: true },
];
const SOCIETY_CHARTS = [
  { id: "trends", title: "Social trends (share of adults)", pct: true, wide: true, trends: true },
  { id: "fabric", title: "Social fabric", pct: true, series: [["religiosity", "Religiosity", "#b5838d"], ["online", "Online life", "#4cc9f0"], ["civic", "Civic engagement", "#06d6a0"]] },
  { id: "well", title: "Wellbeing", pct: true, series: [["happiness", "Happiness", "#ffd166"], ["loneliness", "Loneliness", "#8d99ae"], ["social_trust", "Social trust", "#43aa8b"]] },
  { id: "gens", title: "Generations (share of population)", pct: true, stacked: true, gens: true },
  { id: "family", title: "Family & age", series: [["tfr", "Fertility (TFR)", "#ff70a6"], ["partnered", "Partnered 25–59", "#f4a261"], ["median_age", "Median age", "#adb5bd", "y1"]] },
  { id: "edu", title: "Education, cities & migrants", pct: true, series: [["university", "University degree (25–64)", "#4cc9f0"], ["urban_share", "Living in cities", "#ffd166"], ["immigrant_share", "Born abroad", "#c77dff"]] },
];
const OPINION_CHARTS = [
  { id: "voices", title: "🗣 What people are thinking", wide: true, html: "renderVoices" },
  { id: "dist", title: "Opinions right now: share of adults along each issue", wide: true, html: "renderDistributions" },
  { id: "consensus", title: "Consensus by issue (1 = everyone agrees, 0 = split down the middle)", issueKey: "consensus_" },
  { id: "concern", title: "What people care about (share of attention)", pct: true, stacked: true, issueKey: "concern_" },
  { id: "values", title: "Average values (−1 … +1)", values: true },
  { id: "mood", title: "Overall consensus & public mood", series: [["consensus", "Consensus (all issues)", "#06d6a0"], ["mood_index", "Mood (−1 angry … +1 hopeful)", "#ffd166"]] },
];
const VALUE_COLORS = ["#e63946", "#f4a261", "#c77dff", "#3aa655", "#4cc9f0", "#ffd166", "#a68a64"];
const MEDIA_COLORS = ["#3d7fd9", "#e0454f", "#9a6b2f", "#3aa655", "#bfc5d2"];
const SECTOR_COLORS = ["#a68a64", "#8d99ae", "#4cc9f0", "#c77dff", "#90be6d"];
const MARKET_KEYS = ["food", "energy", "transport", "phones", "media", "fashion"];
const MARKET_CHARTS = MARKET_KEYS.map((k) => ({ id: `mk_${k}`, title: "", pct: true, stacked: true, market: k }))
  .concat([{ id: "green", title: "Green adoption (energy & transport, eco-weighted)", pct: true, series: [["green_adoption", "Green adoption", "#6cc04a"], ["env_quality", "Environmental quality", "#4cc9f0"]] }]);
const WEALTH_CHARTS = [
  { id: "wsum", title: "Wealth at a glance", wide: true, html: "renderWealthSummary" },
  { id: "lorenz", title: "Lorenz curve: share of all wealth held by the poorest x% of adults", html: "renderLorenz" },
  { id: "whist", title: "How many people hold how much (real wealth)", html: "renderWealthHist" },
  { id: "wshares", title: "Who holds the wealth", pct: true, series: [["wealth_top1", "Top 1%", "#ff5f57"], ["wealth_top10", "Top 10%", "#ffb000"], ["wealth_mid40", "Middle 40%", "#39ff88"], ["wealth_bottom50", "Bottom 50%", "#4fd1ff"]] },
  { id: "wmed", title: "Median vs average wealth (real, k)", series: [["wealth_median", "Median adult", "#39ff88"], ["wealth_mean", "Average adult", "#ffb000"]] },
  { id: "wineq", title: "Inequality & debt", series: [["gini_wealth", "Gini wealth", "#ffb000"], ["gini_income", "Gini income", "#4fd1ff"], ["in_debt", "Adults in debt", "#ff5f57"]] },
  { id: "house", title: "Housing: home ownership & real house prices", series: [["home_ownership", "Home ownership", "#39ff88"], ["house_price", "House price index (real)", "#ffb000", "y1"]] },
  { id: "isrc", title: "Where household income comes from", pct: true, stacked: true, series: [["income_labor", "Wages", "#39ff88"], ["income_capital", "Capital & interest", "#ffb000"], ["income_transfers", "Benefits & pensions", "#4fd1ff"]] },
  { id: "wgroups", title: "Who owns what", wide: true, html: "renderWealthGroups" },
  { id: "mobility", title: "Social mobility: wealth fifth then → now", wide: true, html: "renderMobility" },
];
const DISTRICT_CHARTS = [
  { id: "city", title: "The country, district by district", wide: true, html: "renderCity" },
  { id: "district", title: "District", wide: true, html: "renderDistrict" },
  { id: "power", title: "Who has the say: money and political power", wide: true, html: "renderPower" },
  { id: "pwsay", title: "Share of political power", pct: true, series: [["pw_power_top10", "Richest 10%", "#ffb000"], ["pw_power_bottom50", "Poorer half", "#4fd1ff"]] },
  { id: "pwdon", title: "Where political donations come from", pct: true, series: [["pw_donations_top1", "Richest 1%", "#ff5f57"], ["pw_donations_top10", "Richest 10%", "#ffb000"], ["pw_donations_bottom50", "Poorer half", "#4fd1ff"]] },
  { id: "funds", title: "Party war chests (share of money raised)", pct: true, funds: true },
  { id: "capture", title: "Money power: lobbying strength & weight of money in councils", series: [["pw_capture", "Lobbying pull on policy", "#ff5f57"], ["d_money_power", "Money's weight in local votes", "#ffb000", "y1"]] },
  { id: "seg", title: "Segregation: rich and poor in different districts", series: [["d_segregation", "Segregation (0 mixed – 1 apart)", "#ffb000"], ["d_amenity_gap", "Amenity gap rich vs poor", "#39ff88", "y1"]] },
  { id: "rent", title: "Rents and displacement", series: [["d_rent_burden", "Median rent / income (renters)", "#4fd1ff"], ["d_displaced_year", "Pushed out by rent this year", "#ff5f57", "y1"]] },
  { id: "dlog", title: "Recent local decisions", wide: true, html: "renderDistrictLog" },
];
const FAITH_CHARTS = [
  { id: "mvlist", title: "Faiths and radical movements founded by citizens", wide: true, html: "renderMovements" },
  { id: "cohorts", title: "😢 Injected suffering: what became of them", wide: true, html: "renderCohorts" },
  { id: "faiths", title: "Religious landscape (share of adults)", pct: true, mvcat: "religion" },
  { id: "radicals", title: "Radical movements (share of adults)", pct: true, mvcat: "political" },
  { id: "secular", title: "Secularisation", series: [["secular", "No faith", "#6f9a7c"], ["religiosity", "Average religiosity", "#ffd166"], ["new_faith_share", "In new faiths", "#c77dff"]] },
  { id: "violence", title: "Radicalisation & political violence", series: [["radical_share", "In radical groups", "#ffb000"], ["militant_share", "In militant groups", "#ff5f57"], ["political_violence", "Violent incidents (per month)", "#ff5f57", "y1"]] },
];
const CHART_PAGES = { faith: FAITH_CHARTS, econ: ECON_CHARTS, politics: POLITICS_CHARTS, society: SOCIETY_CHARTS, opinions: OPINION_CHARTS, markets: MARKET_CHARTS, wealth: WEALTH_CHARTS, districts: DISTRICT_CHARTS };
const currentCharts = () => CHART_PAGES[S.chartPage] || ECON_CHARTS;

function chartSeries(def) {
  if (def.parties) return S.summary.politics.parties.map((p) => [`poll_${p.short}`, p.short, p.color]);
  if (def.mvcat) return (S.summary.movements?.items || []).filter((m) => m.cat === def.mvcat).map((m) => [`mv_${m.id}`, `${m.icon} ${m.name}`, mvColor(m)]);
  if (def.funds) return S.summary.politics.parties.map((p) => [`funds_${p.short}`, p.short, p.color]);
  if (def.trends) return S.summary.society.trends.map((t) => [`trend_${t.key}`, `${t.icon} ${t.label}`, trendColor(t.key)]);
  if (def.gens) return S.meta.generations.map((g, i) => [`gen_${g}`, g, GEN_COLORS[i]]);
  if (def.values) return S.meta.issues.map((k, i) => [`value_${k}`, k, VALUE_COLORS[i]]);
  if (def.issueKey) return S.meta.issues.map((k, i) => [`${def.issueKey}${k}`, k, VALUE_COLORS[i]]);
  if (def.market) return (S.summary.markets?.all_products || []).filter((p) => p.market === def.market).map((p) => [`mshare_${p.id}`, p.name, p.color]);
  if (def.media) return (S.summary.media?.outlets || []).map((o, i) => [`media_${o.key}`, o.name, MEDIA_COLORS[i]]);
  if (def.sectors) return S.meta.sectors.map((k, i) => [`emp_${k}`, k, SECTOR_COLORS[i % SECTOR_COLORS.length]]);
  return def.series;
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
  for (const d of currentCharts()) if (d.market) { const m = (S.summary.markets?.markets || []).find((x) => x.key === d.market); d.title = m ? `${m.icon} ${m.label}: market shares` : d.market; }
  box.innerHTML = currentCharts().map((d) => `<div class="card chart-card" ${d.wide ? 'style="grid-column:1/-1"' : ""}><h3>${d.title}</h3>${d.html ? `<div class="html-card" id="html-${d.id}"></div>` : `<div class="chart-box"><canvas id="ch-${d.id}"></canvas></div>`}</div>`).join("");
  Chart.defaults.color = "#6f9a7c";
  Chart.defaults.borderColor = "#12261a";
  Chart.defaults.font.size = 10;
  Chart.defaults.font.family = getComputedStyle(document.documentElement).fontFamily;
  renderHtmlCards();
  for (const d of currentCharts()) {
    if (d.html) continue;
    const series = chartSeries(d);
    const datasets = series.map(([key, label, color, axis], i) => ({
      key, label, data: points(key), borderColor: color, backgroundColor: d.stacked || d.bar ? color + "aa" : color,
      borderWidth: d.stacked ? 0.5 : 1.6, pointRadius: 0, tension: 0.15, yAxisID: axis || "y",
      fill: d.stacked ? (i === 0 ? "origin" : "-1") : d.bar ? "origin" : false,
    }));
    if (d.threshold) datasets.push({ key: null, label: "threshold", data: [], borderColor: "#7b2cbf55", borderDash: [4, 4], borderWidth: 1, pointRadius: 0, threshold: d.threshold });
    const scales = {
      x: { type: "linear", ticks: { maxTicksLimit: 6, callback: (v) => Math.floor(v) } },
      y: { stacked: !!d.stacked, max: d.stacked ? 1 : undefined, min: d.values ? -1 : d.stacked ? 0 : undefined, suggestedMax: d.values ? 1 : undefined,
           ticks: { maxTicksLimit: 5, callback: d.pct ? (v) => (v * 100).toFixed(0) + "%" : undefined } },
    };
    if (series.some((s) => s[3] === "y1")) scales.y1 = { position: "right", grid: { drawOnChartArea: false }, ticks: { maxTicksLimit: 5 } };
    const chart = new Chart($(`#ch-${d.id}`), {
      type: "line",
      data: { datasets },
      options: {
        animation: false, parsing: false, normalized: true, responsive: true, maintainAspectRatio: false,
        interaction: { mode: "nearest", axis: "x", intersect: false },
        plugins: {
          legend: { labels: { boxWidth: 8, boxHeight: 8, filter: (i, data) => i.text !== "threshold" && !(d.trends && !(data.datasets[i.datasetIndex].data.some((p) => p.y > 0.005))) } },
          decimation: { enabled: !d.stacked, algorithm: "lttb", samples: 300 },
          tooltip: { callbacks: { label: (c) => `${c.dataset.label}: ${d.pct ? (c.parsed.y * 100).toFixed(1) + "%" : c.parsed.y.toFixed(2)}` } },
        },
        scales,
      },
    });
    S.charts[d.id] = { chart, def: d };
    if (d.trends) for (const ds of datasets) ds.hidden = !ds.data.some((p) => p.y > 0.005);
    updateThreshold(S.charts[d.id]);
  }
}

function updateThreshold(c) {
  const t = c.chart.data.datasets.find((ds) => ds.threshold);
  if (!t) return;
  const xs = S.history.year || [];
  t.data = xs.length ? [{ x: xs[0], y: t.threshold }, { x: xs[xs.length - 1], y: t.threshold }] : [];
}

function renderHtmlCards() {
  for (const d of currentCharts()) if (d.html && $(`#html-${d.id}`)) window[d.html]($(`#html-${d.id}`));
}

function appendCharts(from) {
  // charts whose series come and go (new faiths, products, parties) are rebuilt when the set changes
  for (const c of Object.values(S.charts)) {
    const d = c.def;
    if ((d.mvcat || d.market || d.funds || d.parties) && chartSeries(d).length !== c.chart.data.datasets.filter((x) => x.key).length) { buildCharts(); return; }
  }
  renderHtmlCards();
  for (const c of Object.values(S.charts)) {
    for (const ds of c.chart.data.datasets) {
      if (!ds.key) continue;
      // keep the raw array; Chart.js decimation works on a copy
      const fresh = points(ds.key, from);
      const keep = ds.data.filter((p) => p.x < (S.history.year[from] ?? Infinity));
      ds.data = keep.concat(fresh);
    }
    updateThreshold(c);
    if (c.def.trends) for (const ds of c.chart.data.datasets) if (ds.hidden && ds.data.some((p) => p.y > 0.005)) ds.hidden = false;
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
  if (mode === "sat") return lerpColor(A.sat[i]);
  if (A.age[i] < 18) return "#3a4150";
  if (mode === "rel") return `hsl(330,${20 + A.rel[i] * 60}%,${30 + A.rel[i] * 45}%)`;
  if (mode === "online") return `hsl(195,${20 + A.online[i] * 70}%,${25 + A.online[i] * 50}%)`;
  if (mode === "gen") return GEN_COLORS[A.gen[i]];
  if (mode === "protest") return A.protest[i] >= 0 ? "#ff3b4e" : "#39404f";
  if (mode === "media") return A.outlet[i] >= 0 ? MEDIA_COLORS[A.outlet[i]] : "#39404f";
  if (mode === "wealth") { if (!S.wealthRank) return "#39404f"; return lerpColor(S.wealthRank[i]); }
  if (mode === "faith" || mode === "movement") {
    const k = (mode === "faith" ? A.faith : A.mov)?.[i];
    const m = k >= 0 ? S.mvById?.[k] : null;
    return m ? mvColor(m) : "#1d2a22";
  }
  if (mode === "district") { const d = S.summary.districts?.districts[A.dist?.[i]]; return d ? lerpColor(Math.min(Math.max((d.land - 0.7) / 0.9, 0), 1)) : "#39404f"; }
  if (mode === "product") { const pid = (A.owns?.[S.productMarket] || [])[i]; return pid >= 0 ? (S.productColor?.[pid] || "#888") : "#39404f"; }
  const t = S.meta.trend_keys.indexOf(S.trendKey);
  return (A.trends[i] >> t) & 1 ? trendColor(S.trendKey) : "#39404f";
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
    g.addColorStop(0, `rgba(57,255,136,${0.04 + r.urban * 0.06})`);
    g.addColorStop(1, "rgba(57,255,136,0.01)");
    ctx.fillStyle = g;
    ctx.strokeStyle = "rgba(57,255,136,0.3)";
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.ellipse(cx, cy, rx, ry, 0, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    ctx.fillStyle = "rgba(57,255,136,0.85)";
    ctx.font = "600 12px Segoe UI, system-ui, sans-serif";
    ctx.textAlign = "center";
    ctx.fillText(r.name, cx, cy - ry - 6);
  }
  const DS = S.summary?.districts?.districts;
  if (DS) {
    ctx.setLineDash([2, 3]);
    ctx.strokeStyle = "rgba(57,255,136,0.18)";
    ctx.textAlign = "center";
    for (const d of DS) {
      const [cx, cy] = toScreen(d.cx, d.cy);
      const rx = d.r * W * sc, ry = d.r * 1.35 * H * sc;
      ctx.beginPath(); ctx.ellipse(cx, cy, rx, ry, 0, 0, Math.PI * 2); ctx.stroke();
      if (sc > 1.5) { ctx.fillStyle = "rgba(198,240,210,0.6)"; ctx.font = "10px monospace"; ctx.fillText(d.name, cx, cy - ry - 2); }
    }
    ctx.setLineDash([]);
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
  } else if (m === "gen") {
    const present = new Set(S.agents.gen);
    L.innerHTML = S.meta.generations.map((g, i) => (present.has(i) ? `<span><i class="sw" style="background:${GEN_COLORS[i]}"></i>${g}</span>` : "")).join("");
  } else if (m === "rel" || m === "online") {
    const ind = S.summary.society.indicators;
    L.innerHTML = m === "rel" ? `<span>secular</span><i class="grad" style="background:linear-gradient(90deg,hsl(330,20%,30%),hsl(330,80%,75%))"></i><span>devout · national average ${fmtPct(ind.religiosity, 0)}</span>`
      : `<span>offline</span><i class="grad" style="background:linear-gradient(90deg,hsl(195,20%,25%),hsl(195,90%,75%))"></i><span>always online · average ${fmtPct(ind.online, 0)}</span>`;
  } else if (m === "faith" || m === "movement") {
    S.mvById = mvById();
    const cat = m === "faith" ? "religion" : "political";
    const items = (S.summary.movements?.items || []).filter((x) => x.cat === cat && x.active && x.share > 0.002);
    L.innerHTML = items.map((x) => `<span><i class="sw" style="background:${mvColor(x)}"></i>${x.icon} ${escapeHtml(x.name)}</span>`).join("") || `<span class="muted">nobody yet</span>`;
  } else if (m === "district") {
    L.innerHTML = `<span>cheap district</span><i class="grad" style="background:linear-gradient(90deg,#ff5d6c,#ffd666,#3ccf8e)"></i><span>expensive (land value)</span>`;
  } else if (m === "wealth") {
    L.innerHTML = `<span>poorest</span><i class="grad" style="background:linear-gradient(90deg,#ff5d6c,#ffd666,#3ccf8e)"></i><span>richest (wealth rank)</span>`;
  } else if (m === "product") {
    const mk = (S.summary.markets?.markets || []).find((x) => x.key === S.productMarket);
    L.innerHTML = mk ? mk.products.map((p) => `<span><i class="sw" style="background:${p.color}"></i>${escapeHtml(p.name)} ${(p.share * 100).toFixed(0)}%</span>`).join("") : "";
  } else if (m === "media") {
    const md = S.summary.media;
    L.innerHTML = md.outlets.map((o, i) => `<span><i class="sw" style="background:${MEDIA_COLORS[i]}"></i>${escapeHtml(o.name)} ${(o.share * 100).toFixed(0)}%${o.open ? "" : " (closed)"}${o.captured ? " (state-run)" : ""}</span>`).join("");
  } else if (m === "protest") {
    const p = S.summary.society.protest;
    L.innerHTML = `<span><i class="sw" style="background:#ff3b4e"></i>${p ? `protesting ${escapeHtml(p.label)} (${fmtPct(p.size)})` : "no protest right now"}</span>`;
  } else if (m === "trend") {
    const t = S.summary.society.trends.find((x) => x.key === S.trendKey) || S.summary.society.trends[0];
    L.innerHTML = `<span><i class="sw" style="background:${trendColor(t.key)}"></i>${t.icon} ${t.label}: ${fmtPct(t.share)} of adults (${t.phase})</span>`;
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
  const gm = S.summary.gamemaster;
  if (gm) {
    if (document.activeElement !== $("#gmAuto")) $("#gmAuto").checked = gm.autonomous;
    if (document.activeElement !== $("#gmEvery")) { $("#gmEvery").value = gm.months_between; $("#gmEveryLbl").textContent = Math.round(gm.months_between); }
  }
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
$("#gmAuto").addEventListener("change", (e) => api("/api/gm", { autonomous: e.target.checked }));
$("#gmEvery").addEventListener("input", (e) => { $("#gmEveryLbl").textContent = e.target.value; });
$("#gmEvery").addEventListener("change", (e) => api("/api/gm", { months_between: +e.target.value }));
$("#gmNow").addEventListener("click", () => api("/api/gm", { now: true }));
$("#shockFreq").addEventListener("input", (e) => { $("#shockFreqLbl").textContent = e.target.value + "×"; });
$("#shockFreq").addEventListener("change", (e) => api("/api/shocks/random", { frequency: +e.target.value }));

// ------------------------------------------------------------------ agentic Game Master
const EFFECT_LABELS = { business_confidence: "Business confidence", export_demand: "Export demand", productivity: "Productivity",
  inflation: "Inflation", tech_growth: "Tech growth", emergency_spending: "Emergency spending", mortality: "Mortality",
  immigration: "Immigration", emigration: "Emigration", crime: "Crime", approval: "Gov. approval", happiness: "Happiness", wealth_shock: "Wealth (one-off)" };
function renderPlan(res) {
  const p = res.plan, e = p.effects || {};
  const chips = [];
  for (const [k, l] of Object.entries(EFFECT_LABELS)) {
    const v = e[k];
    if (v && Math.abs(v) > 1e-4) chips.push(`<span class="${v > 0 === !["mortality", "emigration", "crime", "inflation"].includes(k) ? "pos" : "neg"}">${l} ${v > 0 ? "+" : ""}${(v * 100).toFixed(k === "approval" ? 0 : 1)}%</span>`);
  }
  for (const [s, v] of Object.entries(e.sector_demand || {})) if (Math.abs(v) > 1e-4) chips.push(`<span>${s} demand ${v > 0 ? "+" : ""}${(v * 100).toFixed(0)}%</span>`);
  for (const [s, v] of Object.entries(e.issue_salience || {})) if (v > 0.05) chips.push(`<span>${s} salience ↑</span>`);
  for (const [s, v] of Object.entries(e.opinion_push || {})) if (Math.abs(v) > 1e-4) chips.push(`<span>${s} opinion ${v > 0 ? "↗" : "↘"}</span>`);
  for (const [s, v] of Object.entries(p.policy_changes || {})) chips.push(`<span>policy: ${S.meta.levers[s]?.label ?? s} → ${S.meta.levers[s]?.unit === "%" ? (v * 100).toFixed(1) + "%" : (+v).toFixed(1)}</span>`);
  const spr = p.spreading;
  const sprTxt = spr && spr.name ? `<div style="margin-top:6px">${spr.emoji || "✨"} <b>${escapeHtml(spr.name)}</b> will spread through social networks${spr.is_fad ? " (a fad)" : ""} — adopters: ${Object.entries(spr.who_adopts || {}).filter(([, v]) => Math.abs(v) > 0.2).map(([k, v]) => (v > 0 ? "" : "not ") + k).join(", ") || "everyone"}.</div>` : "";
  $("#descResult").innerHTML = `<div class="plan"><div class="hl">${escapeHtml(p.headline)}<span class="src ${res.source}">${res.source === "llm" ? "Game Master LLM" : "keyword fallback"}</span></div>
    <div class="muted">${escapeHtml(p.summary || "")} · ${p.duration_months} months · ${escapeHtml(p.region)}</div>
    <div class="mod-summary chips">${chips.join("") || "<span>no numeric effects</span>"}</div>${sprTxt}
    ${res.applied ? `<div class="muted small" style="margin-top:6px">✓ Applied.</div>` : `<button id="descApply" class="primary" style="margin-top:6px">Apply this plan</button>`}</div>`;
  if (!res.applied) $("#descApply").addEventListener("click", () => runDescribe({ plan: p, source: res.source }));
}
async function runDescribe(extra) {
  const text = $("#descText").value.trim();
  if (!text) return;
  $("#descStatus").textContent = "The Game Master is thinking…";
  $$(".describe button").forEach((b) => (b.disabled = true));
  try { renderPlan(await api("/api/describe", { text, ...extra })); $("#descStatus").textContent = ""; }
  catch (err) { $("#descStatus").textContent = "Failed: " + err.message; }
  finally { $$(".describe button").forEach((b) => (b.disabled = false)); }
}
$("#descPreview").addEventListener("click", () => runDescribe({ preview: true }));
$("#descGo").addEventListener("click", () => runDescribe({}));
$("#descText").addEventListener("keydown", (e) => { if (e.key === "Enter" && (e.ctrlKey || e.metaKey)) runDescribe({}); });

// ------------------------------------------------------------------ talk & LLM status
function renderLlmStatus() {
  const L = S.runner?.llm;
  if (!L) return;
  $("#llmStatus").innerHTML = Object.values(L.roles).map((r) => `<div class="llm-role"><b>${r.name === "gm" ? "Game Master" : "Citizens"}</b> <span class="st ${r.state}">${r.state}</span><br>
      ${r.ok} ok · ${r.failures} failed · ${r.retries} retries · ${r.cached} cached<br>${r.latency_ms} ms avg · ${r.tokens.toLocaleString()} tokens
      ${r.message ? `<br><span style="color:var(--warn)">${escapeHtml(r.message)}</span>` : ""}</div>`).join("") +
    `<div class="llm-note">${L.fallbacks} rule-based fallbacks · ${L.cache} prompts in cache${L.servers ? " · " + escapeHtml(L.servers) : ""} · calls logged to data/logs/llm_calls.jsonl</div>`;
  if (document.activeElement !== $("#llmEnabled")) $("#llmEnabled").checked = L.enabled;
  if (document.activeElement !== $("#convN")) { $("#convN").value = L.conversations_per_tick; $("#convNLbl").textContent = L.conversations_per_tick; }
}
function talkItem(c) {
  return `<li class="talk"><div class="meta"><span>${c.date}</span><span>${c.issue}</span><span class="tone-${c.tone}">${c.tone}</span>${c.source === "rules" ? '<span class="rules">rule-based</span>' : ""}</div>
    <div><span class="who" data-id="${c.a}">${escapeHtml(c.a_name)}</span>: ${escapeHtml(c.a_says)} <span class="r">(${c.a_reaction.replace("_", " ")})</span></div>
    <div><span class="who" data-id="${c.b}">${escapeHtml(c.b_name)}</span>: ${escapeHtml(c.b_says)} <span class="r">(${c.b_reaction.replace("_", " ")})</span></div></li>`;
}
function renderTalk() {
  if ($("#tab-talk").classList.contains("hidden")) return;
  const items = (S.talk || []).slice(-60).reverse();
  $("#talkList").innerHTML = items.length ? items.map(talkItem).join("") : `<li class="muted">No conversations yet. Press Play${S.runner?.llm.enabled ? "" : " (LLMs are off; enable them above)"}.</li>`;
  $$("#talkList .who").forEach((el) => el.addEventListener("click", () => selectAgent(+el.dataset.id)));
}
$("#llmEnabled").addEventListener("change", (e) => api("/api/llm", { enabled: e.target.checked }));
$("#convN").addEventListener("input", (e) => { $("#convNLbl").textContent = e.target.value; });
$("#convN").addEventListener("change", (e) => api("/api/llm", { conversations_per_tick: +e.target.value }));


// ------------------------------------------------------------------ data cards (key figures, voices, distributions)
const KEY_FIGURES = [
  ["Population", "population", "int"], ["Real GDP (index)", "gdp_index", "num1"], ["GDP per person (k)", "gdp_per_capita", "num1"],
  ["GDP growth", "growth", "pct"], ["Unemployment", "unemployment", "pct"], ["Inflation", "inflation", "pct"],
  ["Average real wage (k/yr)", "avg_real_wage", "num1"], ["Productivity index", "tech", "num2"], ["Gini (income)", "gini_income", "num2"],
  ["Gini (wealth)", "gini_wealth", "num2"], ["Public debt (% GDP)", "debt_ratio", "pct0"], ["Budget balance (% GDP)", "balance_ratio", "pct"],
  ["Gov. approval", "approval", "pct0"], ["Social trust", "social_trust", "pct0"], ["Consensus", "consensus", "num2"],
  ["Happiness", "happiness", "pct0"], ["Democracy index", "democracy", "num2"], ["Crime index", "crime", "num2"],
];
function fmtVal(v, f) {
  if (v == null || Number.isNaN(v)) return "–";
  return { int: () => Math.round(v).toLocaleString(), num1: () => v.toFixed(1), num2: () => v.toFixed(2), pct: () => (v * 100).toFixed(1) + "%", pct0: () => (v * 100).toFixed(0) + "%" }[f]();
}
function renderKeyFigures(el) {
  const H = S.history, n = (H.month || []).length;
  if (!n) return;
  const at = (k, back) => (n - 1 - back >= 0 && H[k] ? H[k][n - 1 - back] : null);
  const rows = KEY_FIGURES.map(([label, k, f]) => {
    const now = at(k, 0), y1 = at(k, 12), y10 = at(k, 120);
    const d = now != null && y1 != null ? now - y1 : null;
    const arrow = d == null || Math.abs(d) < 1e-6 ? "" : d > 0 ? "▲" : "▼";
    return `<tr><td>${label}</td><td><b>${fmtVal(now, f)}</b></td><td>${fmtVal(y1, f)} <span class="arr">${arrow}</span></td><td>${fmtVal(y10, f)}</td></tr>`;
  }).join("");
  el.innerHTML = `<table class="keyfig"><thead><tr><th></th><th>Now</th><th>1 year ago</th><th>10 years ago</th></tr></thead><tbody>${rows}</tbody></table>`;
}
const MOOD_EMOJI = { hopeful: "🙂", content: "😌", indifferent: "😐", worried: "😟", fearful: "😨", angry: "😠" };
function renderVoices(el) {
  const th = (S.summary.thoughts || []).slice().reverse().slice(0, 12), m = S.summary.mood || {};
  const moods = m.moods ? Object.entries(m.moods).map(([k, v]) => `<span>${MOOD_EMOJI[k]} ${k} ${(v * 100).toFixed(0)}%</span>`).join("") : "";
  const concerns = m.concerns ? Object.entries(m.concerns).slice(0, 4).map(([k, v]) => `<span>${k} ${(v * 100).toFixed(0)}%</span>`).join("") : "";
  el.innerHTML = (moods ? `<div class="chips"><b class="small">Mood of the last ${Math.min(60, (S.summary.thoughts || []).length)} voices:</b>${moods}</div><div class="chips" style="margin-top:3px"><b class="small">On their minds:</b>${concerns}</div>` : "") +
    `<ul class="voices">${th.map((t) => `<li><span class="mood">${MOOD_EMOJI[t.mood] || ""}</span><div><span class="who" data-id="${t.agent}">${escapeHtml(t.name)}</span>
      <span class="muted small">${t.age}, ${escapeHtml(t.archetype)}, ${escapeHtml(t.region)}${t.party ? ", votes " + t.party : ""} · ${t.date}${t.source === "rules" ? " · template" : ""}</span>
      <div>“${escapeHtml(t.thought)}”</div></div></li>`).join("") || "<li class='muted'>Voices appear as the simulation runs.</li>"}</ul>`;
  el.querySelectorAll(".who").forEach((x) => x.addEventListener("click", () => selectAgent(+x.dataset.id)));
}
function renderDistributions(el) {
  const ops = S.summary.opinions, poles = S.meta.issue_poles;
  if (!ops) return;
  const cons = (S.summary.metrics || {}).consensus_by_issue || {};
  el.innerHTML = `<div class="dists">${S.meta.issues.map((k) => {
    const h = ops[k], mx = Math.max(...h, 1), tot = h.reduce((a, b) => a + b, 0) || 1;
    const bars = h.map((c, i) => `<i style="height:${(c / mx) * 100}%;background:hsl(${215 + (i / (h.length - 1)) * 140},65%,55%)" title="${((c / tot) * 100).toFixed(0)}%"></i>`).join("");
    return `<div class="dist"><div class="dhead"><b>${k}</b><span class="muted small">consensus ${(cons[k] ?? 0).toFixed(2)}</span></div>
      <div class="bars">${bars}</div><div class="poles"><span>${poles[k][0]}</span><span>${poles[k][1]}</span></div></div>`;
  }).join("")}</div>`;
}





// ------------------------------------------------------------------ markets
S.productMarket = "transport";
function renderMarkets() {
  const md = S.summary.markets;
  if (!md) return;
  S.productColor = {};
  for (const p of md.all_products) S.productColor[p.id] = p.color;
  const sel = $("#lpMarket"), psel = $("#productSel");
  const opts = md.markets.map((m) => `<option value="${m.key}">${m.icon} ${m.label}</option>`).join("");
  if (sel.dataset.opts !== opts) { sel.innerHTML = opts; sel.dataset.opts = opts; psel.innerHTML = opts; psel.value = S.productMarket; }
  if ($("#tab-markets").classList.contains("hidden")) return;
  const fmtP = (v) => (v >= 1.5 ? "€€€" : v >= 0.9 ? "€€" : "€") + ` ${v.toFixed(2)}`;
  const cards = md.markets.map((m) => {
    const bar = m.products.map((p) => `<i style="width:${p.share * 100}%;background:${p.color}" title="${escapeHtml(p.name)} ${(p.share * 100).toFixed(0)}%"></i>`).join("");
    const rows = m.products.slice().sort((x, y) => y.share - x.share).map((p) => `<tr title="${escapeHtml(p.tagline || "")}">
      <td class="nm"><span class="dot" style="background:${p.color}"></span>${escapeHtml(p.name)}${p.novelty > 0.5 ? '<span class="new">NEW</span>' : ""}${p.planted ? " 🌱" : ""}
        <span class="muted">${p.domestic ? "🏠" : "🌐"} ${escapeHtml(p.maker)}</span></td>
      <td>${fmtP(p.price)}</td><td>q ${p.quality.toFixed(2)}</td><td class="eco">${"🌿".repeat(Math.round(p.eco * 3))}</td><td><b>${(p.share * 100).toFixed(0)}%</b></td></tr>`).join("");
    return `<div class="mk"><h4>${m.icon} ${m.label}</h4><div class="sharebar">${bar}</div><table>${rows}</table></div>`;
  }).join("");
  const launches = md.launches.map((l) => `<li><span class="muted">${l.date}</span> ${escapeHtml(l.name)} — ${escapeHtml(l.kind || "")} by ${escapeHtml(l.maker)} ${l.domestic ? "🏠" : "🌐"}${l.tagline ? ` <i>“${escapeHtml(l.tagline)}”</i>` : ""}</li>`).join("");
  $("#marketsPanel").innerHTML = `<div class="muted small" style="margin-bottom:6px">Green adoption in energy &amp; transport: <b>${(md.green * 100).toFixed(0)}%</b> · 🏠 made in the country, 🌐 imported · € price level, q quality, 🌿 green</div>`
    + cards + (launches ? `<h3>💡 Recent launches</h3><ul class="launches">${launches}</ul>` : "");
}
$("#productSel").addEventListener("change", (e) => { S.productMarket = e.target.value; renderLegend(); S.dirty = true; });
$("#mkFreq").addEventListener("input", (e) => { $("#mkFreqLbl").textContent = e.target.value + "×"; });
$("#mkFreq").addEventListener("change", (e) => api("/api/markets", { frequency: +e.target.value }));
$("#lpGo").addEventListener("click", async () => {
  $("#lpStatus").textContent = "Launching…";
  try {
    await api("/api/product", { market: $("#lpMarket").value, name: $("#lpName").value, kind: $("#lpKind").value, maker: $("#lpMaker").value,
      domestic: $("#lpDom").value === "1", tagline: $("#lpTag").value, price: +$("#lpPrice").value, quality: +$("#lpQual").value, eco: +$("#lpEco").value });
    $("#lpStatus").textContent = "Launched! Watch its market share grow (or not).";
  } catch (err) { $("#lpStatus").textContent = "Failed: " + err.message; }
});

// ------------------------------------------------------------------ politicians: portraits & planting
function nameSeed(s) { let h = 7; for (const ch of s) h = (h * 31 + ch.charCodeAt(0)) >>> 0; return h % 100000; }
function leaderPortrait(p) {
  const L = p.leader;
  return { id: nameSeed(L.name), sex: L.sex || "male", age: L.age, archetype: "urban_professional", status: "Employed",
    sector: "public", party_color: p.color, scene: "street", mood: "content", month: S.summary.month };
}
function plantSpec() {
  const mode = document.querySelector('input[name="plMode"]:checked').value;
  return { name: $("#plName").value, sex: $("#plSex").value, age: +$("#plAge").value, ideas: $("#plIdeas").value,
    charisma: +$("#plChar").value, competence: +$("#plComp").value, agenda: $("#plAgenda").value, mode,
    party: +$("#plParty").value, new_party: { name: $("#plPName").value, short: $("#plPShort").value, color: $("#plPColor").value } };
}
function renderPlan(res) {
  const p = res.plan, pos = p.positions || {}, poles = S.meta.issue_poles;
  const rows = S.meta.issues.map((k) => `<span title="${poles[k][0]} ↔ ${poles[k][1]}">${k}</span><div class="t"><i style="left:${((pos[k] || 0) + 1) * 50}%"></i></div>`).join("");
  const prom = Object.entries(p.promises || {}).map(([k, v]) => `<span>${S.meta.levers[k].label}: ${S.meta.levers[k].unit === "%" ? (v * 100).toFixed(1) + "%" : (+v).toFixed(1)}</span>`).join("");
  $("#plResult").innerHTML = `<div class="plan"><div class="hl">“${escapeHtml(p.slogan || "")}”<span class="src ${res.source}">${res.source === "llm" ? "Game Master LLM" : "keyword reader"}</span></div>
    <div class="muted">${escapeHtml(p.pitch || "")}</div><div class="plan-pos">${rows}</div>
    <div class="mod-summary chips" style="margin-top:6px">${(p.priorities || []).map((x) => `<span>★ ${x}</span>`).join("")}${prom}</div>
    ${res.applied ? `<div class="muted small" style="margin-top:6px">✓ Planted: ${escapeHtml(res.leader)} now leads ${escapeHtml(res.short)}.</div>` : `<button id="plApply" class="primary" style="margin-top:6px">🌱 Plant with this platform</button>`}</div>`;
  if (!res.applied) $("#plApply").addEventListener("click", () => runPlant({ plan: p, source: res.source }));
}
async function runPlant(extra) {
  const spec = plantSpec();
  if (!spec.ideas.trim()) { $("#plStatus").textContent = "Write some campaign ideas first."; return; }
  $("#plStatus").textContent = extra.preview ? "The Game Master is reading the ideas…" : "Planting…";
  $$("#plantBox button").forEach((b) => (b.disabled = true));
  try {
    const r = await fetch("/api/politician", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ ...spec, ...extra }) });
    const j = await r.json();
    if (!r.ok) throw new Error(j.detail || r.status);
    renderPlan(j); $("#plStatus").textContent = "";
  } catch (err) { $("#plStatus").textContent = "Failed: " + err.message; }
  finally { $$("#plantBox button").forEach((b) => (b.disabled = false)); }
}
$("#plPreview").addEventListener("click", () => runPlant({ preview: true }));
$("#plGo").addEventListener("click", () => runPlant({}));
function syncPartySelect() {
  const sel = $("#plParty");
  const opts = S.summary.politics.parties.map((p, i) => `<option value="${i}">${escapeHtml(p.name)} (${p.short})</option>`).join("");
  if (sel.dataset.opts !== opts && document.activeElement !== sel) { const v = sel.value; sel.innerHTML = opts; sel.dataset.opts = opts; if (v) sel.value = v; }
}

// ------------------------------------------------------------------ live stage: one message at a time
const STAGE_MOOD = { hopeful: "happy", content: "content", indifferent: "content", worried: "worried", fearful: "worried", angry: "angry",
  happy: "happy", tired: "tired", sad: "sad", friendly: "happy", civil: "content", heated: "angry", hostile: "angry" };
const ST = { queue: [], cur: null, until: 0, start: 0, paused: false, sec: 3, seen: { thought: -1, talk: -1, event: -1, diary: {} }, primed: false };
// one small waiting list per kind, served round-robin so every kind gets its turn
const STAGE_CAP = { news: 2, thought: 2, talk: 2, diary: 2, speech: 2 };
function stagePush(item) {
  ST.queue.push(item);
  const same = ST.queue.filter((x) => x.cat === item.cat);
  let over = same.length - STAGE_CAP[item.cat];
  for (const x of same) {
    if (over <= 0) break;
    if (item.cat === "talk" && x.reply) continue;
    ST.queue.splice(ST.queue.indexOf(x), 1);
    over--;
    if (item.cat === "talk") {  // drop the reply together with its opening line
      const j = ST.queue.findIndex((y) => y.pair === x.pair);
      if (j >= 0) { ST.queue.splice(j, 1); over--; }
    }
  }
}
const STAGE_ROTATION = ["thought", "speech", "talk", "diary"];
function stagePick() {
  if (ST.cur && ST.cur.pair != null && !ST.cur.reply) {  // a reply follows its opening line
    const j = ST.queue.findIndex((x) => x.pair === ST.cur.pair && x.reply);
    if (j >= 0) return ST.queue.splice(j, 1)[0];
  }
  const n = ST.queue.findIndex((x) => x.cat === "news");
  const people = ST.queue.some((x) => x.cat !== "news" && !x.reply);
  if (n >= 0 && (ST.cur?.cat !== "news" || !people)) return ST.queue.splice(n, 1)[0];
  ST.rot = ST.rot || 0;
  for (let k = 0; k < STAGE_ROTATION.length; k++) {
    const cat = STAGE_ROTATION[(ST.rot + k) % STAGE_ROTATION.length];
    const i = ST.queue.findIndex((x) => x.cat === cat && !x.reply);
    if (i >= 0) { ST.rot = (ST.rot + k + 1) % STAGE_ROTATION.length; return ST.queue.splice(i, 1)[0]; }
  }
  return ST.queue.shift();
}
function stageFeed(isInit) {
  const s = S.summary;
  const th = s.thoughts || [];
  if (ST.seen.thought < 0) ST.seen.thought = isInit && th.length ? th[th.length - 1].seq - 2 : 0;
  const freshTh = th.filter((t) => t.seq > ST.seen.thought);
  if (freshTh.length) ST.seen.thought = freshTh[freshTh.length - 1].seq;
  const llmTh = freshTh.filter((t) => t.source === "llm");
  for (const t of (llmTh.length ? llmTh : freshTh).slice(-1)) {
    stagePush({ cat: "thought", kind: "💭 thought", prio: t.source === "llm" ? 2 : 1, portrait: t.portrait, mood: STAGE_MOOD[t.mood], id: t.agent,
      who: t.name, meta: `${t.age}, ${t.archetype.toLowerCase()}, ${t.region}${t.party ? " · " + t.party : ""}`, text: t.thought });
  }
  const talk = S.talk || [];
  if (ST.seen.talk < 0) ST.seen.talk = isInit && talk.length ? talk[talk.length - 1].seq - 1 : 0;
  let added = 0;
  for (const c of talk) if (c.seq > ST.seen.talk) {
    ST.seen.talk = c.seq;
    if (added++ >= 1) continue; // at most one conversation per update
    const p = c.source === "llm" ? 2 : 1;
    stagePush({ cat: "talk", pair: c.seq, kind: `💬 conversation about ${c.issue}`, prio: p, portrait: c.a_portrait, mood: STAGE_MOOD[c.tone], id: c.a, who: c.a_name, meta: `talking with ${c.b_name.split(" ")[0]}`, text: c.a_says });
    stagePush({ cat: "talk", pair: c.seq, reply: true, kind: `💬 reply · ${c.b_reaction.replace("_", " ")}`, prio: p, portrait: c.b_portrait, mood: STAGE_MOOD[c.tone], id: c.b, who: c.b_name, meta: `answering ${c.a_name.split(" ")[0]}`, text: c.b_says });
  }
  for (const p of s.spotlight || []) {
    const d = p.diary[0];
    if (!d) continue;
    const key = `${d.date}|${d.text.slice(0, 20)}`;
    if (ST.seen.diary[p.id] === key) continue;
    const first = ST.seen.diary[p.id] === undefined;
    ST.seen.diary[p.id] = key;
    if (first && !isInit) continue;
    stagePush({ cat: "diary", kind: `📔 diary · ${d.activity || d.scene}`, prio: 3, portrait: { ...p, scene: d.scene }, mood: d.mood, id: p.id, who: p.name,
      meta: `${p.age}, one of the two lives`, text: d.text });
  }
  ST.seen.speech = ST.seen.speech || new Set();
  for (const sp of (s.campaign && s.campaign.speeches) || []) {
    const key = `${sp.date}|${sp.short}|${sp.headline}`;
    if (ST.seen.speech.has(key)) continue;
    ST.seen.speech.add(key);
    if (isInit) continue;
    const party = s.politics.parties.find((p) => p.short === sp.short);
    stagePush({ cat: "speech", kind: `🎤 campaign speech · ${sp.tone}${sp.planted ? " · 🌱 planted" : ""}`, prio: sp.planted ? 3 : 2,
      portrait: party ? { ...leaderPortrait(party), scene: sp.tone === "angry" || sp.tone === "populist" ? "protest" : "street" } : null,
      mood: { hopeful: "happy", angry: "angry", fearful: "worried", technocratic: "content", populist: "angry" }[sp.tone] || "content",
      who: `${sp.leader} (${sp.short})`, meta: sp.target === "everyone" ? "national TV" : `to ${sp.target}`, text: sp.excerpt || sp.headline });
  }
  for (const e of S.events) if (e.id > ST.seen.event) {
    if (ST.seen.event >= 0 && e.kind === "market" && (e.level || 1) >= 2 && e.text.includes("New ")) stagePush({ cat: "news", kind: "💡 innovation", prio: 3, news: true, who: "Market news", meta: e.date, text: e.text });
    else if (ST.seen.event >= 0 && e.kind === "movement" && (e.level || 1) >= 2) stagePush({ cat: "news", kind: "✊ faith & movements", prio: 4, news: true, who: "News", meta: e.date, text: e.text });
    else if (ST.seen.event >= 0 && e.kind === "district" && (e.level || 1) >= 2) stagePush({ cat: "news", kind: "🏘 local politics", prio: 3, news: true, who: "Local news", meta: e.date, text: e.text });
    else if (ST.seen.event >= 0 && (e.level || 1) >= 3) stagePush({ cat: "news", kind: `📰 ${e.kind}`, prio: 4, news: true, who: s.country + " news", meta: e.date, text: e.text });
    ST.seen.event = Math.max(ST.seen.event, e.id);
  }
}
let typeTimer = null;
function typewrite(el, text) {
  clearInterval(typeTimer);
  const step = Math.max(1, Math.ceil(text.length / 45));  // full text within ~0.7 s
  let n = 0;
  el.classList.add("stage-text-cursor");
  el.textContent = "";
  typeTimer = setInterval(() => {
    n = Math.min(text.length, n + step);
    el.textContent = text.slice(0, n);
    if (n >= text.length) { clearInterval(typeTimer); setTimeout(() => el.classList.remove("stage-text-cursor"), 600); }
  }, 15);
}
function drawNewspaper(cv) {
  cv.width = 32; cv.height = 32;
  const g = cv.getContext("2d");
  const r = (x, y, w, h, c) => { g.fillStyle = c; g.fillRect(x, y, w, h); };
  r(0, 0, 32, 32, "#2b3a55");
  r(5, 4, 22, 25, "#f3efe6"); r(7, 28, 22, 2, "#1b2538"); r(27, 6, 2, 23, "#1b2538");
  r(7, 6, 18, 3, "#1d1d1d"); r(7, 10, 18, 1, "#b5323a");
  r(7, 12, 8, 7, "#9aa3b5"); r(8, 13, 3, 3, "#ffd166");
  for (let y = 12; y < 19; y += 2) r(16, y, 9, 1, "#555");
  for (let y = 21; y < 27; y += 2) r(7, y, 18, 1, "#555");
}
function stageShow(item) {
  ST.cur = item;
  const box = $("#stage");
  box.classList.toggle("news", !!item.news);
  const cv = $("#stageCanvas");
  if (item.portrait) PX.draw(cv, { ...item.portrait, mood: item.mood || "content", month: S.summary.month });
  else drawNewspaper(cv);
  $("#stageWho").innerHTML = item.id != null ? `<a data-id="${item.id}">${escapeHtml(item.who)}</a> <span class="muted small">${escapeHtml(item.meta || "")}</span>`
    : `${escapeHtml(item.who)} <span class="muted small">${escapeHtml(item.meta || "")}</span>`;
  typewrite($("#stageText"), item.text);
  $("#stageKind").textContent = item.kind;
  const a = $("#stageWho a");
  if (a) a.addEventListener("click", () => selectAgent(+a.dataset.id));
  const extra = Math.min(4, Math.max(0, item.text.length - 120) / 60);
  ST.start = Date.now();
  ST.until = ST.start + (ST.sec + extra) * 1000;
}
function stageTick() {
  $("#stageMeta").textContent = ST.queue.length ? `${ST.queue.length} waiting` : "";
  if (ST.paused) return;
  const now = Date.now();
  if (ST.cur && now < ST.until) {
    $("#stageProg").style.width = `${((now - ST.start) / (ST.until - ST.start)) * 100}%`;
    return;
  }
  if (!ST.queue.length) { $("#stageProg").style.width = "100%"; return; }
  stageShow(stagePick());
}
setInterval(stageTick, 200);
$("#stageSec").addEventListener("change", (e) => { ST.sec = +e.target.value; });
$("#stagePause").addEventListener("click", (e) => { ST.paused = !ST.paused; e.target.textContent = ST.paused ? "▶" : "⏸"; });
$("#stageNext").addEventListener("click", () => { ST.until = 0; ST.paused = false; $("#stagePause").textContent = "⏸"; stageTick(); });
$("#mapSize").addEventListener("click", () => { $("#mapWrap").classList.toggle("big"); });

// ------------------------------------------------------------------ two lives (spotlight)
const LIFE_MOOD = { happy: "😄", content: "🙂", tired: "🥱", worried: "😟", sad: "😢", angry: "😠" };
function renderLives() {
  const people = S.summary.spotlight || [];
  const box = $("#lives");
  const sig = JSON.stringify(people.map((p) => [p.id, p.age, p.mood, p.scene, p.status, p.diary[0]?.date, p.life[0]?.date, Math.round(p.happiness * 50), Math.round(p.health * 50), p.party]));
  if (box.dataset.sig === sig) return;
  box.dataset.sig = sig;
  const bar = (label, v, color) => `<span>${label}</span><div class="t"><i style="width:${Math.max(0, Math.min(1, v)) * 100}%;background:${color}"></i></div>`;
  box.innerHTML = people.map((p, slot) => {
    const d = p.diary[0];
    const fam = [p.partner ? `partner ${escapeHtml(p.partner.split(" ")[0])}` : "single", p.children.length ? `${p.children.length} child${p.children.length > 1 ? "ren" : ""}` : ""].filter(Boolean).join(", ");
    const job = p.status === "Employed" ? `works in ${p.sector}` : p.status.toLowerCase();
    const older = p.diary.slice(1).map((x) => `<p><span class="muted">${x.date} ${LIFE_MOOD[x.mood] || ""}</span> ${escapeHtml(x.text)}</p>`).join("");
    return `<div class="life">
      <div class="top"><canvas data-slot="${slot}"></canvas>
        <div><div class="nm"><span class="dot" style="background:${p.party_color}"></span>${escapeHtml(p.name)} <span title="${p.mood}">${LIFE_MOOD[p.mood] || ""}</span></div>
          <div class="sub">${p.age}, ${escapeHtml(p.archetype_label.toLowerCase())}${p.immigrant ? " (born abroad)" : ""}<br>${job} · ${escapeHtml(p.region)}${p.party ? " · votes " + p.party : ""}<br>${fam}</div>
          <div class="bars">${bar("income", p.income_pct, "#ffd166")}${bar("health", p.health, "#3ccf8e")}${bar("happiness", p.happiness, "#4cc9f0")}</div></div></div>
      ${d ? `<div class="bubble"><span class="act">${d.date} · ${escapeHtml(d.activity || d.scene)}${d.source === "rules" ? " · template" : ""}</span>${escapeHtml(d.text)}</div>` : `<div class="bubble"><span class="act">diary</span>Their first diary entry is coming…</div>`}
      <ul class="events">${p.life.slice(0, 3).map((e) => `<li><span class="when">${e.date}</span>${escapeHtml(e.text)}</li>`).join("")}</ul>
      ${older ? `<details><summary>Earlier diary entries</summary>${older}</details>` : ""}
      <div class="acts"><button data-inspect="${p.id}">👤 Inspect</button><button data-shuffle="${slot}">🔀 Someone else</button></div>
    </div>`;
  }).join("") || "<p class='muted'>Loading…</p>";
  box.querySelectorAll("canvas").forEach((cv) => PX.draw(cv, { ...people[+cv.dataset.slot], month: S.summary.month }));
  box.querySelectorAll("[data-inspect]").forEach((b) => b.addEventListener("click", () => selectAgent(+b.dataset.inspect)));
  box.querySelectorAll("[data-shuffle]").forEach((b) => b.addEventListener("click", () => api("/api/spotlight", { action: "shuffle", slot: +b.dataset.shuffle })));
}


// ------------------------------------------------------------------ wealth views (text-mode cards)
const BLOCKS = (v, width = 24) => { const n = Math.max(0, Math.min(width, v * width)); const full = Math.floor(n); return "█".repeat(full) + (n - full > 0.5 ? "▌" : "") ; };
const kfmt = (v) => (Math.abs(v) >= 1000 ? (v / 1000).toFixed(2) + "M" : v.toFixed(0) + "k");
function renderWealthSummary(el) {
  const w = S.summary.wealth, m = w && w.metrics;
  if (!m) { el.textContent = "…"; return; }
  const cell = (l, v, c = "") => `<div class="wcell"><span>${l}</span><b class="${c}">${v}</b></div>`;
  el.innerHTML = `<div class="wgrid">${cell("TOP 1% OWN", (m.wealth_top1 * 100).toFixed(1) + "%", "amber")}${cell("TOP 10% OWN", (m.wealth_top10 * 100).toFixed(1) + "%", "amber")}
    ${cell("BOTTOM 50% OWN", (m.wealth_bottom50 * 100).toFixed(1) + "%")}${cell("MEDIAN ADULT", kfmt(m.wealth_median))}${cell("AVERAGE ADULT", kfmt(m.wealth_mean))}
    ${cell("GINI (WEALTH)", S.summary.econ.gini_wealth.toFixed(2))}${cell("HOME OWNERS", (m.home_ownership * 100).toFixed(0) + "%")}
    ${cell("TYPICAL HOME", w.house_price ? kfmt(w.house_price) : "–")}${cell("IN DEBT", (m.in_debt * 100).toFixed(0) + "%", "red")}
    ${cell("WEALTH TAX / YR", w.wealth_tax_revenue ? kfmt(w.wealth_tax_revenue) : "none")}</div>
    <div class="muted small" style="margin-top:6px">How it's simulated: saving from income, consumption out of wealth (the rich spend a smaller share), capital income paid more than proportionally to the wealthy, random good and bad years on investments, home ownership and house prices, unexpected expenses and consumer debt, inheritance, and wealth & inheritance taxes (⚖ Policy).</div>`;
}
function renderLorenz(el) {
  const L = S.summary.wealth?.lorenz;
  if (!L) return;
  el.innerHTML = `<canvas class="lorenz"></canvas><div class="muted small">dashed = perfect equality · the further the curve sags, the more unequal</div>`;
  const cv = el.querySelector("canvas"), r = cv.getBoundingClientRect();
  const W = (cv.width = Math.max(260, r.width)), H = (cv.height = 190), g = cv.getContext("2d");
  const pad = 26, X = (x) => pad + x * (W - pad * 1.5), Y = (y) => H - pad - Math.max(-0.1, Math.min(1, y)) * (H - pad * 1.6);
  g.strokeStyle = "#1e3a28"; g.lineWidth = 1;
  for (let i = 0; i <= 4; i++) { g.beginPath(); g.moveTo(X(i / 4), Y(0)); g.lineTo(X(i / 4), Y(1)); g.moveTo(X(0), Y(i / 4)); g.lineTo(X(1), Y(i / 4)); g.stroke(); }
  g.setLineDash([4, 4]); g.strokeStyle = "#6f9a7c"; g.beginPath(); g.moveTo(X(0), Y(0)); g.lineTo(X(1), Y(1)); g.stroke(); g.setLineDash([]);
  g.fillStyle = "rgba(255,176,0,0.12)"; g.beginPath(); g.moveTo(X(0), Y(0)); L.forEach((v, i) => g.lineTo(X(i / 20), Y(v))); g.lineTo(X(1), Y(1)); g.closePath(); g.fill();
  g.strokeStyle = "#ffb000"; g.lineWidth = 2; g.beginPath(); L.forEach((v, i) => (i ? g.lineTo(X(i / 20), Y(v)) : g.moveTo(X(0), Y(v)))); g.stroke();
  g.fillStyle = "#6f9a7c"; g.font = "10px monospace";
  [0, 50, 90, 100].forEach((p) => g.fillText(p + "%", X(p / 100) - (p === 100 ? 24 : 8), H - 8));
  g.fillStyle = "#c6f0d2"; g.fillText(`bottom 50% own ${(L[10] * 100).toFixed(1)}%`, X(0.05), Y(0.92)); g.fillText(`bottom 90% own ${(L[18] * 100).toFixed(1)}%`, X(0.05), Y(0.8));
}
function renderWealthHist(el) {
  const w = S.summary.wealth;
  if (!w?.hist) return;
  const tot = w.hist.reduce((a, b) => a + b, 0) || 1, mx = Math.max(...w.hist) / tot || 1;
  el.innerHTML = `<pre class="tbars">${w.hist_labels.map((l, i) => { const v = w.hist[i] / tot;
    return `${l.padStart(8)} ${(v * 100).toFixed(1).padStart(5)}% │${BLOCKS(v / mx, 20)}`; }).join("\n")}</pre>`;
}
S.wealthGroup = "age";
function renderWealthGroups(el) {
  const g = S.summary.wealth?.groups;
  if (!g) return;
  const rows = g[S.wealthGroup] || [], mx = Math.max(1, ...rows.map((r) => r.median));
  const tabs = ["age", "archetype", "region", "education"].map((k) => `<button class="small ${k === S.wealthGroup ? "on" : ""}" data-g="${k}">${k}</button>`).join(" ");
  el.innerHTML = `<div style="margin-bottom:6px">${tabs}</div><table class="ttable"><tr><th>group</th><th>people</th><th>median</th><th></th><th>average</th><th>share of wealth</th><th>own home</th></tr>
    ${rows.map((r) => `<tr><td>${escapeHtml(r.group)}</td><td>${r.n}</td><td>${kfmt(r.median)}</td><td class="bar">${BLOCKS(Math.max(r.median, 0) / mx, 18)}</td><td>${kfmt(r.mean)}</td><td>${(r.share * 100).toFixed(1)}%</td><td>${(r.owners * 100).toFixed(0)}%</td></tr>`).join("")}</table>`;
  el.querySelectorAll("button[data-g]").forEach((b) => b.addEventListener("click", () => { S.wealthGroup = b.dataset.g; renderWealthGroups(el); }));
}
function renderMobility(el) {
  const mob = S.summary.wealth?.mobility;
  if (!mob) { el.innerHTML = `<span class="muted">Needs at least 5 simulated years of data — keep running.</span>`; return; }
  const names = ["poorest 20%", "lower-middle", "middle", "upper-middle", "richest 20%"];
  el.innerHTML = `<div class="muted small">Of the adults in each wealth fifth ${mob.years} years ago (rows), where are they now (columns)?</div>
    <table class="ttable mob"><tr><th>then ↓ / now →</th>${names.map((n) => `<th>${n}</th>`).join("")}</tr>
    ${mob.matrix.map((row, i) => `<tr><td>${names[i]}</td>${row.map((v, j) => `<td style="background:rgba(57,255,136,${(v * 0.85).toFixed(2)});color:${v > 0.45 ? "#021" : "inherit"}">${(v * 100).toFixed(0)}%</td>`).join("")}</tr>`).join("")}</table>
    <div class="muted small">Diagonal = stayed put. ${(mob.matrix[0][0] * 100).toFixed(0)}% of the poorest fifth are still the poorest fifth; ${((mob.matrix[0][3] + mob.matrix[0][4]) * 100).toFixed(0)}% rose to the top two fifths.</div>`;
}


// ------------------------------------------------------------------ districts: pixel city, local votes, power
const BSPR = {
  // tiny procedural pixel buildings on a 12x12 grid; r(x, y, w, h, colour)
  social_housing: (r) => { r(1, 3, 10, 9, "#7d8590"); for (let y = 4; y < 11; y += 2) for (let x = 2; x < 11; x += 2) r(x, y, 1, 1, "#ffe28a"); r(1, 2, 10, 1, "#5a616b"); },
  school: (r) => { r(1, 5, 10, 7, "#b5523b"); r(0, 4, 12, 1, "#7a2e22"); r(5, 8, 2, 4, "#3b2a1a"); r(2, 7, 2, 2, "#9fd6ff"); r(8, 7, 2, 2, "#9fd6ff"); r(6, 0, 1, 4, "#ddd"); r(7, 0, 3, 2, "#39ff88"); },
  clinic: (r) => { r(1, 3, 10, 9, "#e9eef2"); r(5, 4, 2, 6, "#ff4d4d"); r(3, 6, 6, 2, "#ff4d4d"); r(1, 2, 10, 1, "#b8c2cc"); },
  park: (r) => { r(0, 10, 12, 2, "#2f7d32"); r(1, 4, 4, 4, "#3fbf5a"); r(2, 8, 2, 2, "#6b4a2b"); r(7, 2, 4, 5, "#2fa84f"); r(8, 7, 2, 3, "#6b4a2b"); r(5, 9, 2, 1, "#f4d35e"); },
  transit: (r) => { r(0, 10, 12, 1, "#888"); r(0, 11, 12, 1, "#555"); r(1, 5, 10, 5, "#f4d35e"); r(2, 6, 2, 2, "#9fd6ff"); r(5, 6, 2, 2, "#9fd6ff"); r(8, 6, 2, 2, "#9fd6ff"); r(5, 3, 2, 2, "#444"); r(6, 1, 1, 2, "#444"); },
  police: (r) => { r(1, 4, 10, 8, "#2b4c9b"); r(5, 2, 2, 2, "#ff3b3b"); r(3, 6, 2, 2, "#9fd6ff"); r(7, 6, 2, 2, "#9fd6ff"); r(5, 9, 2, 3, "#111"); },
  community: (r) => { r(2, 5, 8, 7, "#c9b79c"); r(5, 1, 2, 4, "#c9b79c"); r(5, 0, 2, 1, "#ffd166"); r(1, 4, 10, 1, "#8a7a62"); r(5, 8, 2, 4, "#5a4632"); r(3, 6, 1, 2, "#ffd166"); r(8, 6, 1, 2, "#ffd166"); },
  luxury: (r) => { r(3, 0, 6, 12, "#4fd1ff"); for (let y = 1; y < 12; y += 2) r(4, y, 4, 1, "#c8f3ff"); r(3, 0, 6, 1, "#ffd166"); r(1, 6, 2, 6, "#2aa7d6"); r(9, 4, 2, 8, "#2aa7d6"); },
  gated: (r) => { r(0, 8, 12, 4, "#6e6e6e"); r(4, 9, 4, 3, "#222"); r(5, 9, 1, 3, "#ffd166"); r(2, 3, 8, 5, "#e8d8b0"); r(1, 2, 10, 1, "#a0522d"); r(5, 5, 2, 3, "#9fd6ff"); },
  private_school: (r) => { r(1, 4, 10, 8, "#7a2e22"); r(0, 3, 12, 1, "#ffd166"); r(5, 0, 2, 3, "#ffd166"); r(3, 6, 2, 2, "#ffd166"); r(7, 6, 2, 2, "#ffd166"); r(5, 9, 2, 3, "#2b1a10"); },
  private_clinic: (r) => { r(1, 3, 10, 9, "#f5f0e6"); r(5, 4, 2, 6, "#2ec27e"); r(3, 6, 6, 2, "#2ec27e"); r(1, 2, 10, 1, "#ffd166"); },
  golf: (r) => { r(0, 6, 12, 6, "#53c653"); r(7, 9, 4, 2, "#4fd1ff"); r(3, 1, 1, 7, "#eee"); r(4, 1, 3, 2, "#ff4d4d"); r(2, 8, 1, 1, "#fff"); },
  offices: (r) => { r(2, 0, 8, 12, "#2c3440"); for (let y = 1; y < 12; y += 2) for (let x = 3; x < 10; x += 2) r(x, y, 1, 1, (x + y) % 3 ? "#ffe28a" : "#4a5566"); },
  mall: (r) => { r(0, 5, 12, 7, "#d9a6ff"); r(0, 4, 12, 1, "#8338ec"); r(2, 2, 8, 2, "#ff70a6"); r(1, 8, 10, 2, "#9fd6ff"); r(5, 10, 2, 2, "#333"); },
  factory: (r) => { r(0, 6, 12, 6, "#8c6b5a"); r(0, 5, 3, 1, "#6d5245"); r(3, 4, 3, 2, "#6d5245"); r(6, 5, 3, 1, "#6d5245"); r(9, 1, 2, 5, "#5a4035"); r(8, 0, 2, 1, "#aaa"); r(10, 0, 2, 1, "#ccc"); r(2, 8, 2, 2, "#ffb000"); r(6, 8, 2, 2, "#ffb000"); },
};
S.selDistrict = 0;
const DQ_COLORS = ["#ff5f57", "#ffb000", "#e9e46a", "#7be08a", "#39ff88"];
const dInfo = () => S.summary.districts;
const dLabel = (t) => (t === "cut_taxes" ? "💸 cut local taxes" : `${dInfo().types[t].icon} ${dInfo().types[t].label}`);

function renderCity(el) {
  const D = dInfo();
  if (!D) return;
  const regs = [...new Set(D.districts.map((d) => d.region))];
  const perRow = Math.max(...regs.map((r) => D.districts.filter((d) => d.region === r).length));
  if (!el.querySelector("canvas")) el.innerHTML = `<div class="city-wrap"><canvas class="city"></canvas></div><div class="muted small">Each tile is a district; each pixel building is something residents voted for or the wealthy paid for. Brighter ground = pricier land. Bottom strip = residents by wealth fifth (red poorest → green richest). Click a district.</div>`;
  const cv = el.querySelector("canvas");
  const avail = Math.max(320, el.clientWidth - 4), gap = 6, cols = 5;
  const tileW = Math.floor((avail - gap * (perRow - 1)) / perRow);
  const plot = Math.floor((tileW - 8) / cols), u = Math.max(1, Math.floor((plot - 1) / 12));
  const tileH = 2 * plot + 30, labH = 14;
  const W = perRow * tileW + gap * (perRow - 1), H = regs.length * (tileH + labH + 6);
  cv.width = W; cv.height = H; cv.style.width = W + "px"; cv.style.height = H + "px";
  const g = cv.getContext("2d");
  g.imageSmoothingEnabled = false;
  g.fillStyle = "#030604"; g.fillRect(0, 0, W, H);
  S.cityRects = [];
  const maxLand = Math.max(...D.districts.map((d) => d.land)), minLand = Math.min(...D.districts.map((d) => d.land));
  regs.forEach((reg, ri) => {
    const y0 = ri * (tileH + labH + 6) + labH;
    g.fillStyle = "#6f9a7c"; g.font = "10px monospace"; g.textAlign = "left";
    g.fillText("── " + reg.toUpperCase() + " " + "─".repeat(Math.max(0, Math.floor(W / 6.2) - reg.length - 4)), 0, y0 - 4);
    D.districts.filter((d) => d.region === reg).forEach((d, k) => {
      const x0 = k * (tileW + gap);
      const t = (d.land - minLand) / Math.max(maxLand - minLand, 1e-6);
      g.fillStyle = `rgb(${10 + 20 * t},${22 + 40 * t},${14 + 20 * t})`;
      g.fillRect(x0, y0, tileW, tileH);
      g.strokeStyle = d.id === S.selDistrict ? "#39ff88" : "#1e3a28"; g.lineWidth = d.id === S.selDistrict ? 2 : 1;
      g.strokeRect(x0 + 0.5, y0 + 0.5, tileW - 1, tileH - 1);
      g.fillStyle = "#c6f0d2"; g.font = "bold 10px monospace";
      g.fillText(d.name, x0 + 4, y0 + 11);
      g.fillStyle = d.land > 1.15 ? "#ffb000" : d.land < 0.85 ? "#ff8a80" : "#6f9a7c"; g.font = "9px monospace"; g.textAlign = "right";
      g.fillText(`×${d.land.toFixed(2)}`, x0 + tileW - 4, y0 + 11); g.textAlign = "left";
      for (let p = 0; p < D.plots; p++) {
        const px = x0 + 4 + (p % cols) * plot + Math.floor((plot - 12 * u) / 2), py = y0 + 15 + Math.floor(p / cols) * plot;
        const b = d.buildings[p];
        if (!b) { g.fillStyle = "rgba(57,255,136,0.06)"; for (let q = 0; q < 12; q += 3) g.fillRect(px + q * u, py + 11 * u, u, u); continue; }
        BSPR[b.type]?.((x, y, w, h, c) => { g.fillStyle = c; g.fillRect(px + x * u, py + y * u, w * u, h * u); });
        if (b.by === "private") { g.fillStyle = "#ffb000"; g.fillRect(px + 11 * u, py, u, u); }
        S.cityRects.push({ x: px, y: py, w: 12 * u, h: 12 * u, d: d.id, label: `${dInfo().types[b.type].label} · ${b.by === "private" ? "private, " + (b.investor || "") : b.by} · ${b.year}` });
      }
      let qx = x0 + 4;
      const qw = tileW - 8;
      d.quintiles.forEach((q, qi) => { g.fillStyle = DQ_COLORS[qi]; g.fillRect(qx, y0 + tileH - 7, q * qw, 4); qx += q * qw; });
      S.cityRects.push({ x: x0, y: y0, w: tileW, h: tileH, d: d.id, label: `${d.name}: ${d.n} adults, median wealth ${kfmt(d.median_wealth)}` });
    });
  });
  if (!cv.dataset.bound) {
    cv.dataset.bound = 1;
    const hit = (e) => { const r = cv.getBoundingClientRect(), x = e.clientX - r.left, y = e.clientY - r.top; return S.cityRects.find((q) => x >= q.x && x <= q.x + q.w && y >= q.y && y <= q.y + q.h); };
    cv.addEventListener("mousemove", (e) => { const h = hit(e); cv.title = h ? h.label : ""; });
    cv.addEventListener("click", (e) => { const h = hit(e); if (!h) return; S.selDistrict = h.d; renderHtmlCards(); });
  }
}

function renderDistrict(el) {
  const D = dInfo();
  if (!D) return;
  if (el.contains(document.activeElement) && document.activeElement.tagName === "SELECT") return;
  const d = D.districts[S.selDistrict] || D.districts[0];
  const T = D.types;
  const v = d.vote;
  const voteHtml = v ? `<div class="muted small">Last council vote (${v.date}): share of residents vs share of the say (money buys say)</div>
    <table class="ttable"><tr><th>option</th><th>residents</th><th></th><th>say</th><th></th></tr>
    ${v.options.map((o) => `<tr class="${o.type === v.winner ? "win" : ""}"><td>${dLabel(o.type)}</td><td>${(o.equal * 100).toFixed(0)}%</td><td class="bar cyan">${BLOCKS(o.equal, 10)}</td><td>${(o.weighted * 100).toFixed(0)}%</td><td class="bar">${BLOCKS(o.weighted, 10)}</td></tr>`).join("")}</table>
    ${v.money_decided ? `<div class="warnline">💰 Money decided: most residents wanted ${dLabel(v.majority)}, the council chose ${dLabel(v.winner)}.</div>` : ""}` : `<div class="muted small">No council vote yet this cycle.</div>`;
  const opts = Object.entries(T).map(([k, t]) => `<option value="${k}">${t.icon} ${t.label}${t.public ? "" : " (private)"}</option>`).join("");
  el.innerHTML = `<div class="dhead"><b>${escapeHtml(d.name)}</b> <span class="muted">${escapeHtml(d.region)}</span>
      <select id="dSel">${D.districts.map((x) => `<option value="${x.id}" ${x.id === d.id ? "selected" : ""}>${escapeHtml(x.name)} · ${escapeHtml(x.region)}</option>`).join("")}</select></div>
    <div class="wgrid">
      <div class="wcell"><span>ADULTS</span><b>${d.n}</b></div>
      <div class="wcell"><span>LAND / PRICES</span><b class="${d.land > 1.15 ? "amber" : d.land < 0.85 ? "red" : ""}">×${d.land.toFixed(2)}</b></div>
      <div class="wcell"><span>MEDIAN WEALTH</span><b>${kfmt(d.median_wealth)}</b></div>
      <div class="wcell"><span>RENT / YR</span><b>${kfmt(d.rent)}</b></div>
      <div class="wcell"><span>HOME OWNERS</span><b>${(d.owners * 100).toFixed(0)}%</b></div>
      <div class="wcell"><span>AVG INCOME</span><b>${kfmt(d.income)}</b></div>
      <div class="wcell"><span>LOCAL BUDGET</span><b>${kfmt(d.budget)}</b></div>
      <div class="wcell"><span>LOCAL TAX</span><b>${d.tax_cut ? "cut (" + d.tax_cut + " mo)" : "normal"}</b></div>
    </div>
    <div class="qbar" title="residents by national wealth fifth">${d.quintiles.map((q, i) => `<i style="width:${q * 100}%;background:${DQ_COLORS[i]}"></i>`).join("")}</div>
    <div class="muted small">residents by wealth fifth: poorest ← → richest</div>
    <h4>Buildings (${d.buildings.length}/${D.plots} plots)</h4>
    <table class="ttable blist">${d.buildings.map((b, k) => `<tr title="${T[b.type].desc}"><td>${T[b.type].icon} ${T[b.type].label}</td><td class="muted small">${T[b.type].desc}</td><td>${b.by === "private" ? `<span class="amber">private</span>${b.investor ? " · " + escapeHtml(b.investor) : ""}` : b.by}</td><td>${b.year}</td><td><button class="small" data-dem="${k}" title="demolish">✕</button></td></tr>`).join("")}</table>
    <div class="row"><select id="dBuildType">${opts}</select><button id="dBuild" class="small">🏗 Build here (state pays)</button> <span id="dMsg" class="red small"></span></div>
    <h4>Local democracy</h4>${voteHtml}`;
  if (S.dBuildType) el.querySelector("#dBuildType").value = S.dBuildType;
  el.querySelector("#dBuildType").onchange = (e) => { S.dBuildType = e.target.value; };
  el.querySelector("#dSel").onchange = (e) => { S.selDistrict = +e.target.value; renderHtmlCards(); };
  el.querySelector("#dBuild").onclick = async () => {
    const t = el.querySelector("#dBuildType").value;
    S.dBuildType = t;
    try { await api("/api/district", { district: d.id, type: t }); } catch (e) { el.querySelector("#dMsg").textContent = "Cannot build: no free plot, or already 3 of these."; }
  };
  el.querySelectorAll("button[data-dem]").forEach((b) => (b.onclick = () => api("/api/district", { district: d.id, action: "demolish", index: +b.dataset.dem })));
}

function renderPower(el) {
  const P = S.summary.power, Dst = dInfo()?.stats;
  if (!P?.metrics?.power_top10) { el.textContent = "…"; return; }
  const m = P.metrics;
  const row = (name, pop, keys) => `<tr><td>${name}</td><td>${pop}</td>${keys.map((k) => `<td>${(m[k] * 100).toFixed(0)}%</td>`).join("")}</tr>`;
  const x10 = m.power_top10 / 0.1, x50 = m.power_bottom50 / 0.5;
  const maxF = Math.max(1, ...P.funds.map((f) => f.raised));
  el.innerHTML = `<div class="bigline">The richest 10% hold <b class="amber">${(m.power_top10 * 100).toFixed(0)}%</b> of political power (<b class="amber">${x10.toFixed(1)}×</b> their numbers); the poorer half hold <b>${(m.power_bottom50 * 100).toFixed(0)}%</b> (${x50.toFixed(2)}×).</div>
    <table class="ttable"><tr><th>group</th><th>people</th><th>votes cast</th><th>donations</th><th>council say</th><th>overall</th></tr>
      <tr><td>richest 10%</td><td>10%</td><td>${(m.vote_top10 * 100).toFixed(0)}%</td><td>${(m.donations_top10 * 100).toFixed(0)}%</td><td>${((Dst?.voice_top10 || 0) * 100).toFixed(0)}%</td><td class="amber">${(m.power_top10 * 100).toFixed(0)}%</td></tr>
      <tr><td>poorer half</td><td>50%</td><td>${(m.vote_bottom50 * 100).toFixed(0)}%</td><td>${(m.donations_bottom50 * 100).toFixed(0)}%</td><td>${((Dst?.voice_bottom50 || 0) * 100).toFixed(0)}%</td><td>${(m.power_bottom50 * 100).toFixed(0)}%</td></tr></table>
    <h4>Party war chests (raised per year, real k) → vote edge</h4>
    <pre class="tbars">${P.funds.map((f, i) => `${f.party.padEnd(5)} ${kfmt(f.raised).padStart(6)} │${BLOCKS(f.raised / maxF, 18).padEnd(18)}│ ${P.money_bonus[i] >= 0 ? "+" : ""}${P.money_bonus[i].toFixed(2)}`).join("\n")}</pre>
    <h4>Lobbying: policy pulled toward what the richest want (strength ${(P.capture * 100).toFixed(0)}%)</h4>
    <div class="muted small">${P.pull.length ? P.pull.map((p) => `${escapeHtml(p.lever)}: ${p.delta > 0 ? "+" : ""}${p.unit === "%" ? (p.delta * 100).toFixed(1) + "pp" : p.delta.toFixed(2)}`).join(" · ") : "no measurable pull right now"}</div>
    <div class="muted small" style="margin-top:6px">Money buys a say through donations (campaign spending shifts votes), lobbying (pulls government policy), higher turnout and wealth-weighted influence in district councils. Campaign finance limits (⚖ Policy) cap donations and add public funding; corruption and weak democracy make money count more.</div>`;
}

function renderDistrictLog(el) {
  const D = dInfo();
  if (!D) return;
  const nm = (k) => D.districts[k]?.name || "?";
  el.innerHTML = D.log.length ? `<table class="ttable dlog">${D.log.map((e) => e.kind === "council"
    ? `<tr><td>${e.date}</td><td>${escapeHtml(nm(e.district))}</td><td>🗳 council: ${dLabel(e.winner)}${e.built ? "" : " (saving up)"}</td><td>${e.money_decided ? `<span class="amber">💰 majority wanted ${dLabel(e.majority)}</span>` : ""}</td></tr>`
    : `<tr><td>${e.date}</td><td>${escapeHtml(nm(e.district))}</td><td>🏗 planning: ${dLabel(e.type)} — ${(e.equal_yes * 100).toFixed(0)}% of residents for, ${(e.weighted_yes * 100).toFixed(0)}% of the say → ${e.approved ? "approved" : "blocked"}${e.investor ? " · financed by " + escapeHtml(e.investor) : ""}${e.demolished ? " · demolished " + dInfo().types[e.demolished].label.toLowerCase() : ""}</td><td>${e.money_decided ? '<span class="amber">💰 money decided</span>' : ""}</td></tr>`).join("")}</table>` : `<span class="muted">No local decisions yet — councils vote once a year.</span>`;
}


// ------------------------------------------------------------------ faiths, radical movements, injected suffering
const MV_PALETTE = ["#ffd166", "#c77dff", "#4fd1ff", "#f4a261", "#ff5f57", "#2a9d8f", "#e9c46a", "#ff7b00", "#8ecae6", "#b5e48c", "#f15bb5", "#c9b79c"];
const mvColor = (m) => (m.established ? m.color : MV_PALETTE[m.id % MV_PALETTE.length]);
const mvById = () => { const o = {}; for (const m of S.summary.movements?.items || []) o[m.id] = m; return o; };

function mvCard(m) {
  const pct = (m.share * 100).toFixed(1);
  const badges = [`<span class="badge">${escapeHtml(m.kind_label)}</span>`];
  if (m.stage) badges.push(`<span class="badge ${m.stage === "militant" ? "bad" : ""}">${m.stage}</span>`);
  if (m.planted) badges.push(`<span class="badge">🌱 yours</span>`);
  if (m.exploit) badges.push(`<span class="badge bad">${m.cat === "religion" ? "exploitative cult" : "grifter"}${m.skimmed ? " · took " + kfmt(m.skimmed) : ""}</span>`);
  if (m.exposed) badges.push(`<span class="badge bad">🔎 exposed</span>`);
  if (!m.active) badges.push(`<span class="badge">ended</span>`);
  const who = (id, name) => (id >= 0 && name ? `<a href="#" class="who" data-id="${id}">${escapeHtml(name)}</a>` : "—");
  const facts = [];
  if (m.endorse) facts.push(`tells members to vote ${m.endorse}`);
  if (m.party) facts.push(`became party ${m.party}`);
  if (m.incidents) facts.push(`<span class="red">${m.incidents} violent incidents</span>`);
  if (m.arrests) facts.push(`${m.arrests} leaders arrested/convicted`);
  if (m.treasury > 1) facts.push(`treasury ${kfmt(m.treasury)}`);
  const stance = Object.entries(m.doctrine).map(([k, v]) => `${k} ${v > 0 ? "+" : ""}${v.toFixed(1)}`).join(" · ");
  return `<div class="mvcard ${m.active ? "" : "dim"}" style="border-left-color:${mvColor(m)}">
    <div class="mvhead"><span class="mvicon">${m.icon}</span><b>${escapeHtml(m.name)}</b> ${badges.join(" ")}<span class="mvpct">${pct}%</span></div>
    <div class="muted small">${m.established ? "established" : `founded ${m.founded} by ${who(m.founder, m.founder_name)}`}${m.leader_name && m.leader !== m.founder ? ` · led by ${who(m.leader, m.leader_name)}` : ""}${m.region ? " · " + escapeHtml(m.region) : ""}${m.ended ? " · " + escapeHtml(m.ended) : ""}</div>
    <div class="mvbar"><i style="width:${Math.min(m.share / 0.25, 1) * 100}%;background:${mvColor(m)}"></i></div>
    ${m.creed ? `<div class="creed">“${escapeHtml(m.creed)}”</div>` : ""}
    ${m.tenets.length ? `<div class="small">${m.tenets.map((t) => "▸ " + escapeHtml(t)).join("<br>")}</div>` : ""}
    <div class="muted small">${stance ? "stance: " + stance : ""}${facts.length ? " · " + facts.join(" · ") : ""}${m.cat === "political" ? ` · militancy ${(m.militancy * 100).toFixed(0)}%` : ""}</div>
  </div>`;
}

function renderMovements(el) {
  const M = S.summary.movements;
  if (!M) return;
  const pick = (cat) => { const all = M.items.filter((m) => m.cat === cat); return all.filter((m) => m.active).concat(all.filter((m) => !m.active).slice(0, 3)); };
  const rel = pick("religion"), pol = pick("political");
  const mt = M.metrics;
  el.innerHTML = `<div class="wgrid">
      <div class="wcell"><span>NO FAITH</span><b>${(mt.secular * 100).toFixed(0)}%</b></div>
      <div class="wcell"><span>NEW FAITHS</span><b>${(mt.new_faith_share * 100).toFixed(1)}%</b></div>
      <div class="wcell"><span>IN RADICAL GROUPS</span><b class="${mt.radical_share > 0.05 ? "amber" : ""}">${(mt.radical_share * 100).toFixed(1)}%</b></div>
      <div class="wcell"><span>IN MILITANT GROUPS</span><b class="${mt.militant_share > 0 ? "red" : ""}">${(mt.militant_share * 100).toFixed(1)}%</b></div>
      <div class="wcell"><span>VIOLENT INCIDENTS / YR</span><b class="${M.incidents_year ? "red" : ""}">${M.incidents_year}</b></div>
    </div>
    <div class="mvcols"><div><h4>🙏 Faiths</h4>${rel.map(mvCard).join("") || '<span class="muted">none</span>'}</div>
    <div><h4>✊ Radical movements</h4>${pol.map(mvCard).join("") || '<span class="muted">None yet. They grow out of grievance: unemployment, falling incomes, distrust, suffering.</span>'}</div></div>`;
  el.querySelectorAll(".who").forEach((a) => a.addEventListener("click", (e) => { e.preventDefault(); selectAgent(+a.dataset.id); }));
}

function renderCohorts(el) {
  const C = S.summary.movements?.cohorts || [];
  if (!C.length) { el.innerHTML = `<span class="muted">No one injected yet. Use 😢 Inject suffering in the ⚡ Modifiers tab, then watch who radicalises, converts or recovers.</span>`; return; }
  el.innerHTML = `<div class="city-wrap"><table class="ttable dlog"><tr><th>who</th><th>since</th><th>alive</th><th>radical</th><th>new faith</th><th>protest</th><th>recovered</th><th>jobless</th><th>grievance</th><th>where they went</th><th>meet them</th></tr>
    ${C.map((c) => `<tr><td>${escapeHtml(c.label)}</td><td>${c.date}</td><td>${c.alive}/${c.n}${c.died ? ` <span class="muted">✝${c.died}</span>` : ""}${c.emigrated ? ` <span class="muted">✈${c.emigrated}</span>` : ""}</td>
      <td class="${c.radical ? "red" : ""}">${c.radical}</td><td>${c.religion}</td><td>${c.protesting}</td><td class="${c.recovered ? "amber" : ""}">${c.recovered}</td><td>${c.unemployed}</td><td>${c.grievance.toFixed(2)}</td>
      <td class="small">${c.joined.map(([n, k]) => `${escapeHtml(n)} (${k})`).join(", ") || "—"}</td>
      <td>${c.sample.map((i) => `<a href="#" class="who" data-id="${i}">#${i}</a>`).join(" ")}</td></tr>`).join("")}</table></div>`;
  el.querySelectorAll(".who").forEach((a) => a.addEventListener("click", (e) => { e.preventDefault(); selectAgent(+a.dataset.id); }));
}

function initMovementForms() {
  const M = S.summary?.movements;
  if (!M || $("#mvKind").dataset.ready) return;
  $("#mvKind").dataset.ready = 1;
  const fillKinds = () => {
    const k = M.kinds[$("#mvCat").value];
    $("#mvKind").innerHTML = `<option value="">kind: let it emerge</option>` + Object.entries(k).map(([key, l]) => `<option value="${key}">${l}</option>`).join("");
    $("#mvBeliefs").placeholder = $("#mvCat").value === "religion"
      ? "What do they believe? e.g. 'The sea is holy, share everything, no money, honour the ancestors'"
      : "What do they want? e.g. 'Seize the empty houses, tax the rich, no more evictions'";
  };
  $("#mvCat").addEventListener("change", fillKinds);
  fillKinds();
  $("#sufKind").innerHTML = Object.entries(M.suffering).map(([k, l]) => `<option value="${k}">${l}</option>`).join("");
  const regions = S.meta.regions.map((r, i) => `<option value="region:${i}">in ${r.name}</option>`).join("");
  const dists = (S.summary.districts?.districts || []).map((d) => `<option value="district:${d.id}">in ${d.name} (${d.region})</option>`).join("");
  $("#sufWhere").innerHTML = `<option value="random">anywhere</option><option value="poorest">among the poorest</option>${regions}${dists}`;
  $("#mvGo").addEventListener("click", async () => {
    const body = { cat: $("#mvCat").value, kind: $("#mvKind").value || null, beliefs: $("#mvBeliefs").value, name: $("#mvName").value,
      intensity: +$("#mvIntensity").value, founder: $("#mvUseAgent").checked && S.selected >= 0 ? S.selected : null };
    $("#mvStatus").textContent = "founding…";
    try { await api("/api/movement", body); $("#mvStatus").textContent = "✓ founded — see 🙏 Faith & movements"; $("#mvBeliefs").value = ""; $("#mvName").value = ""; }
    catch (e) { $("#mvStatus").textContent = "failed: " + e.message; }
  });
  $("#mvAuto").addEventListener("change", (e) => api("/api/movement", { enabled: e.target.checked }));
  $("#sufGo").addEventListener("click", async () => {
    const body = { count: +$("#sufCount").value, kind: $("#sufKind").value, where: $("#sufWhere").value, newcomers: $("#sufNew").checked, label: $("#sufLabel").value };
    try { const r = await api("/api/suffering", body); $("#sufStatus").textContent = `✓ ${r.n} people — follow them on 🙏 Faith & movements`; $("#sufLabel").value = ""; }
    catch (e) { $("#sufStatus").textContent = "failed: " + e.message; }
  });
}

function updateMovementForms() {
  const M = S.summary?.movements;
  if (!M) return;
  S.mvById = mvById();
  initMovementForms();
  if (document.activeElement !== $("#mvAuto")) $("#mvAuto").checked = M.enabled;
  $("#mvAgentName").textContent = S.selected >= 0 && S.agentDetail ? `(${S.agentDetail.name})` : "(click someone on the map first)";
}

// ------------------------------------------------------------------ front page & toasts
function renderFrontPage() {
  const s = S.summary;
  const major = S.events.filter((e) => (e.level || 1) >= 3);
  const head = major[major.length - 1];
  const recent = S.events.filter((e) => (e.level || 1) >= 2 && e !== head).slice(-5).reverse();
  const papers = (s.media && s.media.front) || [];
  const th = s.thoughts || [];
  const voice = th.filter((t) => t.source === "llm").slice(-1)[0] || th.slice(-1)[0];
  $("#frontpage").innerHTML = `<div class="fp-top"><span class="masthead">📰 ${escapeHtml(s.country)} Today</span><span class="d">${s.date}</span></div>
    <div class="fp-sit">${escapeHtml(s.situation || "")}</div>
    ${head ? `<div class="fp-head"><span class="when">${head.date}</span>${escapeHtml(head.text)}</div>` : ""}
    <ul class="fp-recent">${recent.map((e) => `<li><span class="when">${e.date}</span>${escapeHtml(e.text)}</li>`).join("")}</ul>
    ${voice ? `<div class="fp-voice">${MOOD_EMOJI[voice.mood] || "🗣"} “${escapeHtml(voice.thought)}” <span class="muted">— ${escapeHtml(voice.name)}, ${voice.age}, ${escapeHtml(voice.region)}</span></div>` : ""}
    ${papers.length ? `<div class="fp-papers">${papers.map((p) => `<div class="paper" title="${escapeHtml(p.lean)}"><div class="name"><span>${escapeHtml(p.outlet)}</span><span>${p.date}</span></div><div class="hl">${escapeHtml(p.headline)}</div></div>`).join("")}</div>` : ""}`;
}
let lastToast = 0;
function toast(ev, runner) {
  const now = Date.now();
  const paused = runner && !runner.running && runner.pause_on_major;
  if (!paused && now - lastToast < 2000) return;
  lastToast = now;
  const el = document.createElement("div");
  el.className = "toast";
  el.innerHTML = `<span class="when">${ev.date} · ${ev.kind}</span>${escapeHtml(ev.text)}${runner && runner.resume_in != null ? '<span class="paused">⏸ Paused briefly for this; continues by itself.</span>' : ""}`;
  $("#toasts").appendChild(el);
  while ($("#toasts").children.length > 2) $("#toasts").firstChild.remove();
  setTimeout(() => el.remove(), paused ? 12000 : 6000);
}

// ------------------------------------------------------------------ politics (campaigns & government)
function renderPolitics() {
  if ($("#tab-politics").classList.contains("hidden") || !S.summary.campaign) return;
  const c = S.summary.campaign, parties = S.summary.politics.parties;
  const P = (short) => parties.find((p) => p.short === short) || { color: "#888", name: short };
  const src = (s) => `<span class="srcb ${s}">${s === "llm" ? "LLM" : "rules"}</span>`;
  const sec = (title, body) => (body ? `<div class="pol-sec"><h3>${title}</h3>${body}</div>` : "");
  const lev = (k, v) => `${S.meta.levers[k].label}: ${S.meta.levers[k].unit === "%" ? (v * 100).toFixed(1) + "%" : v.toFixed(1)}`;
  const maxM = Math.max(0.05, ...c.momentum.map(Math.abs));
  const mom = parties.map((p, i) => {
    const v = c.momentum[i], w = (Math.abs(v) / maxM) * 50;
    const pos = v >= 0 ? `left:50%;width:${w}%` : `left:${50 - w}%;width:${w}%`;
    return `<span>${p.short}</span><div class="t"><i style="background:${p.color};${pos}"></i></div><span>${v >= 0 ? "+" : ""}${v.toFixed(2)}</span>`;
  }).join("");
  const title = { campaign: "🗳 Election campaign", manifestos: "📜 Manifesto season", "elections suspended": "⛔ Elections suspended" }[c.phase] || "🏛 Governing";
  const sub = (c.months_to_election != null ? `election in ${c.months_to_election} months` : "") + (c.pending ? ` · ${c.pending} LLM jobs running` : "");
  const head = `<div class="pol-head"><b>${title}</b><span class="muted small">${sub}</span></div>
    <div class="mom" title="Campaign momentum: vote bonus from speeches, the debate and the focus group">${mom}</div>`;
  const mans = c.manifestos.filter(Boolean).map((m) => `<div class="card2"><div class="top"><span class="dot" style="background:${P(m.short).color}"></span><b>${m.short}</b>
      <span class="slogan">“${escapeHtml(m.slogan)}”</span>${src(m.source)}</div><div>${escapeHtml(m.pitch)}</div>
      <div class="tags">${m.priorities.map((x) => `<span>★ ${x}</span>`).join("")}${Object.entries(m.promises).map(([k, v]) => `<span>${lev(k, v)}</span>`).join("")}</div></div>`).join("");
  const sp = c.speeches.slice().reverse().slice(0, 8).map((s) => `<div class="card2"><div class="top"><span class="dot" style="background:${P(s.short).color}"></span><b>${escapeHtml(s.headline)}</b>${src(s.source)}</div>
      <div class="ex">“${escapeHtml(s.excerpt)}”</div><div class="tags"><span>${s.date}</span><span>to ${escapeHtml(s.target)}</span><span>${s.issue}</span><span>${s.tone}</span>${s.attack !== "none" ? `<span>attacks ${s.attack}</span>` : ""}<span>${s.audience} listeners</span></div></div>`).join("");
  const d = c.debate;
  const deb = d ? `<div class="card2"><div class="top"><b>📺 ${d.date}: ${d.winner} wins</b>${src(d.source)}</div><div>${escapeHtml(d.summary)}</div>
      ${Object.entries(d.lines || {}).map(([s, l]) => `<div class="quote"><span class="dot" style="background:${P(s).color}"></span> <b>${s}</b> (${d.scores[s]}/10): ${escapeHtml(l)}</div>`).join("")}</div>` : "";
  const f = c.focus;
  const bars = f ? parties.map((p) => `<span>${p.short}</span><div class="b" title="focus group (LLM)"><i style="width:${(f.llm_share[p.short] || 0) * 100}%;background:${p.color}"></i></div><div class="b" title="rule model"><i style="width:${(f.rule_share[p.short] || 0) * 100}%;background:${p.color};opacity:.45"></i></div>`).join("") : "";
  const quotes = f ? f.votes.slice(0, 8).map((v) => `<div class="quote"><b data-id="${v.agent}">${escapeHtml(v.name)}</b> → ${v.vote}${v.rule_vote && v.rule_vote !== v.vote ? ` <span class="muted">(model said ${v.rule_vote})</span>` : ""}: ${escapeHtml(v.reason)}</div>`).join("") : "";
  const fg = f ? `<div class="card2"><div class="top"><b>🗣️ ${f.date}: ${f.votes.length} voters, LLM vs rule model</b></div><div class="fg">${bars}</div>
      <div class="muted small">left: focus group (LLM) · right: rule model · the difference shifts the national vote (capped)</div>${quotes}</div>` : "";
  const ag = c.agreement;
  const agt = ag ? `<div class="card2"><div class="top"><b>🤝 ${escapeHtml(ag.headline)}</b>${src(ag.source)}</div><div>${escapeHtml(ag.summary)}</div>
      <div class="tags">${ag.changes.map((x) => `<span>${escapeHtml(x)}</span>`).join("")}</div></div>` : "";
  const bud = c.budgets.slice().reverse().map((b) => `<div class="card2"><div class="top"><b>💶 Budget ${b.year}: ${escapeHtml(b.headline)}</b>${src(b.source)}</div>
      <div class="muted">${b.passed ? "✓ passed" : "✗ defeated"} ${b.yes}–${b.no}. ${escapeHtml(b.justification)}</div>
      <div class="tags">${b.readable.map((x) => `<span>${escapeHtml(x)}</span>`).join("")}</div></div>`).join("");
  const empty = mans || sp || agt || bud ? "" : "<p class='muted'>Campaigns start 8 months before each election. Press Play.</p>";
  const md = S.summary.media;
  const media = md ? `<div class="card2">${md.outlets.map((o, i) => `<div class="quote"><span class="dot" style="background:${MEDIA_COLORS[i]}"></span> <b>${escapeHtml(o.name)}</b> <span class="muted">${escapeHtml(o.lean)} · ${(o.share * 100).toFixed(0)}% of adults${o.open ? "" : " · CLOSED"}${o.captured ? " · state-controlled" : ""}</span></div>`).join("")}</div>` +
    (md.archive || []).slice().reverse().slice(0, 3).map((a) => `<div class="card2"><div class="top"><b>${a.date}: ${escapeHtml(a.event)}</b></div>${a.stories.map((st) => `<div class="quote"><b>${escapeHtml(st.outlet)}</b> <span class="muted">[${st.angle.replace("_", " ")}, ${st.issue}]</span> ${escapeHtml(st.headline)}${st.source === "llm" ? "" : ' <span class="srcb rules">rules</span>'}</div>`).join("")}</div>`).join("") : "";
  $("#politicsPanel").innerHTML = head + sec("📰 Media", media) + sec("Manifestos", mans) + sec("TV debate", deb) + sec("Focus group", fg) + sec("Speeches", sp) +
    sec("Coalition agreement", agt) + sec("Budgets", bud) + empty;
  $$("#politicsPanel .quote b[data-id]").forEach((el) => el.addEventListener("click", () => selectAgent(+el.dataset.id)));
}

// ------------------------------------------------------------------ social trends
function renderTrends() {
  const soc = S.summary.society;
  $("#trendList").innerHTML = soc.trends.map((t) => `
    <div class="trend" title="${escapeHtml(t.desc)}">
      <span class="ic">${t.icon}</span>
      <span>${t.label} <span class="ph ${t.phase}">${t.phase}</span></span>
      <span class="muted small">${t.active ? fmtPct(t.share, 0) : ""}</span>
      ${t.active ? `<button data-k="${t.key}" data-a="stop" title="Suppress">✕</button>` : `<button data-k="${t.key}" data-a="start" title="Seed this trend">Start</button>`}
      <div class="bar"><i style="width:${Math.min(t.share * 100 * 2, 100)}%;background:${trendColor(t.key)}"></i></div>
    </div>`).join("");
  $$("#trendList button").forEach((b) => b.addEventListener("click", () => api("/api/trend", { key: b.dataset.k, action: b.dataset.a })));
  if (document.activeElement !== $("#trendFreq")) { $("#trendFreq").value = soc.trend_frequency; $("#trendFreqLbl").textContent = soc.trend_frequency + "×"; }
  const sel = $("#trendSel");
  const opts = soc.trends.map((t) => `<option value="${t.key}">${t.icon} ${escapeHtml(t.label)}</option>`).join("");
  if (sel.dataset.opts !== opts) { sel.innerHTML = opts; sel.dataset.opts = opts; sel.value = S.trendKey; }
}
$("#trendFreq").addEventListener("input", (e) => { $("#trendFreqLbl").textContent = e.target.value + "×"; });
$("#trendFreq").addEventListener("change", (e) => api("/api/society", { trend_frequency: +e.target.value }));
$("#trendSel").addEventListener("change", (e) => { S.trendKey = e.target.value; renderLegend(); S.dirty = true; });

// ------------------------------------------------------------------ regime & leaders
function renderRegime() {
  const rg = S.summary.regime, pol = S.summary.politics, reveal = S.summary.reveal;
  const bar = (v, color) => `<div class="t"><i style="width:${v * 100}%;background:${color}"></i></div>`;
  const col = (v) => (v >= 0.7 ? "#3ccf8e" : v >= 0.45 ? "#ffb547" : "#ff5d6c");
  $("#regime").innerHTML = `<div class="head"><b>${rg.label}</b><span class="muted">democracy index ${rg.index.toFixed(2)}${rg.democratic ? "" : " · protests are repressed"}${rg.elections_suspended ? " · elections suspended" : ""}</span></div>
    <div class="inst">${Object.entries(rg.institutions).map(([k, v]) => `<span>${rg.labels[k]}</span>${bar(v, col(v))}<span>${v.toFixed(2)}</span>`).join("")}
    <span>Corruption</span>${bar(Math.min(rg.corruption * 5, 1), "#e63946")}<span>${(rg.corruption * 100).toFixed(1)}%</span></div>`;
  if (document.activeElement !== $("#reveal")) $("#reveal").checked = reveal;
  const agOpts = (cur) => Object.entries(S.meta.agendas).map(([k, l]) => `<option value="${k}" ${k === cur ? "selected" : ""}>${l}</option>`).join("");
  $("#leaders").innerHTML = pol.parties.map((p, i) => {
    const L = p.leader;
    const ag = L.agenda ?? "unknown";
    const tenure = Math.floor((S.summary.month - L.since_month) / 12);
    return `<div class="leader with-face">
      <canvas data-leader="${i}"></canvas>
      <span class="nm">${escapeHtml(L.name)}${L.planted ? '<span class="planted">🌱 planted</span>' : ""} <span class="muted small">${p.short}${pol.coalition.includes(i) ? (i === pol.pm ? " · head of government" : " · in government") : ""}</span></span>
      <span class="ag ${ag} ${L.exposed ? "exposed" : ""}">${L.exposed ? "exposed: " : ""}${L.agenda_label}</span>
      <div class="sub"><span>age ${L.age}</span><span>charisma ${(L.charisma * 100).toFixed(0)}</span><span>competence ${(L.competence * 100).toFixed(0)}</span><span>${tenure}y as leader</span>
        ${reveal ? `<select data-p="${i}" title="Set secret agenda">${agOpts(L.agenda)}</select><button data-p="${i}" data-a="expose">Expose</button><button data-p="${i}" data-a="replace">Replace</button>` : ""}</div>
      ${L.ideas ? `<div class="ideas">“${escapeHtml(L.ideas.slice(0, 160))}${L.ideas.length > 160 ? "…" : ""}”</div>` : ""}
    </div>`;
  }).join("");
  $$("#leaders canvas[data-leader]").forEach((cv) => PX.draw(cv, leaderPortrait(pol.parties[+cv.dataset.leader])));
  $$("#leaders select").forEach((s) => s.addEventListener("change", () => api("/api/leader", { party: +s.dataset.p, agenda: s.value })));
  $$("#leaders button").forEach((b) => b.addEventListener("click", () => api("/api/leader", { party: +b.dataset.p, action: b.dataset.a })));
}
$("#reveal").addEventListener("change", (e) => api("/api/reveal", { enabled: e.target.checked }));
$$("#chartTabs button").forEach((b) => b.addEventListener("click", () => {
  S.chartPage = b.dataset.page;
  $$("#chartTabs button").forEach((x) => x.classList.toggle("active", x === b));
  buildCharts();
}));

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
  const keep = (e) => (f === "important" ? (e.level || 1) >= 2 : !f || e.kind === f);
  const items = S.events.filter(keep).slice(-200).reverse();
  $("#news").innerHTML = items.map((e) => `<li class="l${e.level || 1}"><span class="d">${e.date}</span><span class="badge ${e.kind}">${e.kind}</span>${escapeHtml(e.text)}</li>`).join("");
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
  S.agentDetail = a;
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
    ["Wealth (real, k)", a.wealth], ["Home owner", a.home_owner ? "yes" : "no (renting)"],
    ["District", a.district ? `<a href="#" class="dlink" data-d="${a.district_id}">${escapeHtml(a.district)}</a>` : "–"],
    ["Political influence", a.influence != null ? `${a.influence}× average` : "–"],
    ["Faith", a.faith ? escapeHtml(a.faith) : "none"], ["Movement", a.movement ? `<span class="amber">${escapeHtml(a.movement)}</span>` : "–"],
    ...(a.suffering ? [["Suffering", `<span class="red">yes — ${a.suffering} months of hardship left</span>`]] : []), ["Health", a.health], ["Trust in government", a.trust], ["Satisfaction", a.satisfaction],
    ["Party (loyalty)", `${a.party ?? "–"} (${a.loyalty})`], ["Last vote", a.last_vote ?? "–"], ["Reads", a.reads ?? "–"],
    ...Object.entries(a.owns || {}).map(([m, n]) => [`Owns (${m})`, escapeHtml(n)]),
    ["Unemployed months", a.unemployed_months], ["Social ties", a.neighbors.length], ["Conversations", a.conversations],
    ["Generation", a.generation], ["Religiosity", a.religiosity], ["Online life", a.online], ["Civic engagement", a.civic],
    ["Happiness", a.happiness], ["Grievance", a.grievance], ["Protesting", a.protesting ? "yes — " + a.protesting : "no"],
  ];
  const trendChips = a.trends.map((k) => { const t = S.summary.society.trends.find((x) => x.key === k); return `<span>${t.icon} ${t.label}</span>`; }).join("");
  $("#tab-agent").innerHTML = `<div class="insp">
    <h2>${escapeHtml(a.name)} <span class="muted small">#${a.id}</span></h2>
    <div class="persona">${escapeHtml(a.persona)}</div>
    ${a.alive && a.age >= 16 ? `<div class="follow-btns"><button data-follow="0">📌 Follow (left)</button><button data-follow="1">📌 Follow (right)</button></div>` : ""}
    ${a.thought ? `<div class="thought">${MOOD_EMOJI[a.thought.mood] || "💭"} “${escapeHtml(a.thought.thought)}” <span class="muted small">(${a.thought.date})</span></div>` : ""}
    <table>${rows.map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join("")}</table>
    <h3>Positions <span class="muted small">(white = view, orange = self-interest pull, ★ = salient)</span></h3>${issues}
    <h3>Trends they follow</h3><div class="chips">${trendChips || "<span class='muted'>none</span>"}</div>
    <h3>Personality</h3><div class="b5">${b5}</div>
    <h3>Family</h3><div class="rel">${[rel(a.partner, "partner"), rel(a.mother, "mother"), rel(a.father, "father"), ...a.children.map((c) => rel(c, "child"))].filter(Boolean).join(" ") || "<span class='muted'>none</span>"}</div>
    <h3>Memory</h3><div class="muted">${a.memory ? escapeHtml(a.memory).split(" | ").join("<br>") : "Nothing memorable yet."}</div>
    <h3>Recent conversations</h3><ul class="talk-list" id="agentTalk"><li class="muted">…</li></ul>
  </div>`;
  api(`/api/talk?agent=${id}`).then((items) => {
    if (S.selected !== id || !$("#agentTalk")) return;
    $("#agentTalk").innerHTML = items.length ? items.slice(-6).reverse().map(talkItem).join("") : "<li class='muted'>None yet.</li>";
    $$("#agentTalk .who").forEach((el) => el.addEventListener("click", () => selectAgent(+el.dataset.id)));
  });
  $$("#tab-agent .rel a").forEach((el) => el.addEventListener("click", () => selectAgent(+el.dataset.id)));
  $$("#tab-agent [data-follow]").forEach((b) => b.addEventListener("click", () => api("/api/spotlight", { agent: a.id, slot: +b.dataset.follow })));
  $$("#tab-agent .dlink").forEach((l) => l.addEventListener("click", (e) => { e.preventDefault(); S.selDistrict = +l.dataset.d; $('#chartTabs button[data-page="districts"]').click(); }));
}

function showTab(name) {
  $$(".tabs button").forEach((b) => b.classList.toggle("active", b.dataset.tab === name));
  $$(".tab").forEach((t) => t.classList.toggle("hidden", t.id !== `tab-${name}`));
  if (name === "talk") renderTalk();
  if (name === "politics") renderPolitics();
  if (name === "markets") renderMarkets();
}
$$(".tabs button").forEach((b) => b.addEventListener("click", () => showTab(b.dataset.tab)));

// ------------------------------------------------------------------ controls
$("#btnPlay").addEventListener("click", () => api("/api/control", { action: "play" }));
$("#btnPause").addEventListener("click", () => api("/api/control", { action: "pause" }));
$("#btnStep").addEventListener("click", () => api("/api/control", { action: "step" }));
$("#btnElection").addEventListener("click", () => api("/api/control", { action: "election" }));
$("#speed").addEventListener("input", (e) => { $("#speedLbl").textContent = fmtSpeed(sliderToMs(+e.target.value)); });
function updatePauseLabel() {
  const b = $("#btnPause");
  if (S.resumeAt && S.resumeAt > Date.now()) {
    b.textContent = `⏸ big news · ${Math.ceil((S.resumeAt - Date.now()) / 1000)}s`;
    b.title = "Paused briefly for big news; continues by itself. Press Play to continue now.";
  } else { b.textContent = "⏸ Pause"; b.title = "Pause"; }
}
setInterval(updatePauseLabel, 500);
$("#pauseMajor").addEventListener("change", (e) => api("/api/speed", { pause_on_major: e.target.checked }));
$("#speed").addEventListener("change", (e) => api("/api/speed", { interval_ms: sliderToMs(+e.target.value) }));
$("#mpt").addEventListener("change", (e) => api("/api/speed", { months_per_tick: +e.target.value }));
$$("#colorMode button").forEach((b) => b.addEventListener("click", () => {
  S.colorMode = b.dataset.mode;
  $("#trendSel").classList.toggle("hidden", S.colorMode !== "trend");
  $("#productSel").classList.toggle("hidden", S.colorMode !== "product");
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
$("#btnHelp").addEventListener("click", () => $("#helpDlg").showModal());
$("#btnReset").addEventListener("click", () => { $("#resetPop").value = S.summary.population; $("#resetDlg").showModal(); });
$("#resetDlg").addEventListener("close", async () => {
  if ($("#resetDlg").returnValue !== "ok") return;
  S.selected = -1; S.edgesVersion = -1;
  await api("/api/reset", { population: +$("#resetPop").value, seed: $("#resetSeed").value });
});
window.addEventListener("keydown", (e) => {
  if (["INPUT", "SELECT", "TEXTAREA"].includes(e.target.tagName) || e.target.isContentEditable) return;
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
