# Society Simulator

A local, offline, agent-based simulation of a small country (“Veldmark”) over decades: people, families,
jobs, the economy, parties, elections, coalitions, social trends, protests, and the slow erosion or
renewal of democracy. You watch and steer it from a dashboard in your browser.

The core runs on plain Python and numpy: every agent's numbers update each simulated month under
classic agent-based rules. Phase 2 adds local LLMs (via llama.cpp) for conversations, speeches and
headlines, and their outcomes feed back into the numbers.

Nothing leaves your machine. The dashboard listens only on `127.0.0.1` and has no CDN, cloud API,
API key or telemetry. Chart.js is bundled in `gui/static/vendor/`.

---

## Quick start (Windows 11, PowerShell)

### 1. Install Python 3.12

```powershell
winget install -e --id Python.Python.3.12
```

Close and reopen PowerShell afterwards. `py -3.12 --version` should print `Python 3.12.x`.
(You can also use the installer from python.org; tick “Add python.exe to PATH”.)

### 2. Get the project and create a virtual environment

```powershell
cd $HOME\Documents
git clone https://github.com/henriharmaala1-source/Assembly-grapher.git
cd Assembly-grapher\society_sim

py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
```

If `Activate.ps1` is blocked with “running scripts is disabled on this system”, run this once and try again:

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

### 3. Run

Double-click **`start.bat`**, or run from PowerShell (with the venv active):

```powershell
python run.py
```

Your browser opens <http://127.0.0.1:8765/>. Press **Play**.

Useful options:

```powershell
python run.py --population 2000 --seed 7     # bigger world, different seed
python run.py --headless 600                 # 50 years without GUI, prints a summary and writes a CSV
python run.py --port 8800 --no-browser
```

Saves go to `data\saves\`, CSV exports to `data\exports\`, and logs to `data\logs\`.

---

## The dashboard

| Area | What it does |
|---|---|
| **Top bar** | Play / pause / step (Space and → also work), speed, *time per tick* (1, 3, 6 or 12 months), snap election, save/load, CSV export, new world (population and seed), regime status. |
| **Map** | Agents as dots in five regions, sized by wealth. Colour by party, ideology, employment status, trust, satisfaction, religiosity, online life, generation, protest participation or a chosen trend. Scroll to zoom, drag to pan; zoom in or tick *Links* to see the social network; hover over an agent to see their friends. Click an agent to inspect them. |
| **KPIs and parliament** | Population, growth, unemployment, inflation, approval, Gini, debt, polarization, policy rate and crime, plus the seat bar showing the governing coalition. |
| **Leaders & regime** | Democracy index and its four institutions (press, courts, fair elections, civil liberties), corruption, and each party leader. Leaders' agendas are **secret** until exposed. Tick **👁 Reveal secrets** (god mode) to see them, change them, force an exposé or replace a leader. |
| **Charts, Economy & politics** | GDP per capita, unemployment/inflation/rate, inequality, approval and trust, party vote intention, polarization (dispersion and bimodality), public finances, population and crime, democracy and corruption. |
| **Charts, Society & trends** | Trend adoption, religiosity/online/civic life, happiness and loneliness, generations, average values on all 7 issues, fertility and age, education/cities/migrants, protests. |
| **⚡ Modifiers** | Inject shocks with adjustable strength and duration: pandemic, market crash, energy/inflation shock, major war, global recession, natural disaster, refugee wave, government scandal, technology boom, crime wave. Toggle random events. Start or suppress social trends. |
| **⚖ Policy** | Sliders for every policy lever. Manual changes override the government until the next election. |
| **👤 Agent** | Persona, numbers, opinions (with self-interest pulls), personality, trends followed, family (clickable). |
| **News** | Elections, governments, policy programmes, shocks, trends, protests, power grabs, exposés, all filterable. |

---

## What is simulated

**People.** Each agent has an age, sex, region, family, education, job and sector, wage, income, wealth,
health and Big Five personality. They hold positions from −1 to 1 on 7 issues: taxes, welfare,
immigration, environment, security, tradition↔progress and regional autonomy, each with a personal
salience. They also have a party, loyalty, trust in government, religiosity, online life, civic
engagement, happiness and grievance. Personas come from 10 value archetypes (urban professional,
rural traditionalist, union worker, entrepreneur, …) correlated with region, age and personality.

**Demography.** Ageing, health, Gompertz mortality, partnering, births (affected by child benefit,
religiosity, education and unemployment), coming of age (education path and worldview), retirement,
internal migration toward jobs, immigration (policy quota) and emigration.

**Economy.** Five sectors with productivity and technology growth. Firms hire and fire toward
demand-driven targets. Wages respond to labour scarcity and a minimum wage. Taxes are progressive
income tax, VAT and corporate tax; transfers are unemployment benefit, pensions, child benefit and
student grants. Programme spending raises education, health and infrastructure quality, cuts crime,
and improves the environment. There is inflation, a central bank following a Taylor rule (with a
shadow rate below zero), public debt and interest, and austerity when debt gets too high.

**Politics.** Four parties with platforms that adapt to their voters. Voting combines issue proximity,
party loyalty, the economy, leader charisma, incumbency fatigue and (in rigged regimes) fraud.
Seats are allocated by D'Hondt with a threshold, and the smallest compact majority forms a coalition.
Governments move policy gradually toward their platform.

**Anti-consensus.** Bounded-confidence conversations, backfire between distant views (stronger
online), self-interest pulls and core values formed in youth all work against consensus, and new
generations are as diverse as the old ones. Polarization is tracked on the dashboard; a news warning
appears if opinions collapse toward consensus.

**Society.** Eleven social trends spread through the friendship network by complex contagion and have
lifecycles (emerging → mainstream → fading), and each changes numbers. Examples: a green lifestyle
lowers spending, remote work moves people to the countryside, a crypto bubble booms then busts
savers, a labour movement pushes up wages, conspiracy beliefs erode trust, a new social platform
raises polarization, and startup culture speeds up innovation. Protests start when aggrieved people
see their friends aggrieved too. They raise the salience of an issue, cost the government approval,
win policy concessions, and can turn into general strikes.

**Regimes and secret agendas.** Every party leader may secretly be *corrupt* (skims the budget, so
spending achieves less), *captured* by donors (tilts taxes toward the rich) or *authoritarian*
(attempts escalating power grabs: broadcaster, courts, election commission, emergency powers, and
finally postponing elections). Courts, press, coalition partners and civil society can block power
grabs. A free press and independent courts expose secret agendas, causing scandals and resignations.
**Only democracies (index ≥ 0.5) can see a government fall to mass protests.** In hybrid or
authoritarian regimes, protests are repressed (fear raises the cost of joining), elections are
rigged or suspended, and only a sustained mass uprising can end in revolution.

---

## Configuration (`config.yaml`)

The most useful settings:

- `seed`: fixed seed for reproducible runs (`null` for random).
- `population.initial`: 200 by default; 2,000+ works (about 40 ms per simulated month).
- `time.months_per_tick`, `time.tick_interval_ms`: default speed.
- `opinion.*`: bounded-confidence radius, step size, backfire, self-interest and core-value pulls,
  generational drift.
- `politics.secret_agenda`: chance that a new leader is corrupt, captured or authoritarian.
  `politics.initial_democracy` sets the starting strength of institutions.
- `society.trend_frequency`, `society.protest_threshold`.
- `shocks.random`, `shocks.frequency`: let the Game Master inject random events.
- `parties`, `regions`, `sectors`, `policy`: the country itself.

---

## Project layout

```
society_sim/
  run.py               entry point (dashboard or --headless)
  config.yaml          all settings
  start.bat            Windows launcher
  sim/                 world state, engine, shocks, history, config
  agents/              population store, personas, demography, social network, opinion dynamics
  economy/             sectors, labour market, taxes & transfers, macro loop
  politics/            parties, elections, government/coalitions, policy levers, leaders, regime
  society/             social trends, culture, wellbeing, protests, generations
  llm/                 (phase 2) local LLM client
  gui/                 FastAPI + WebSocket server, static dashboard with bundled Chart.js
  tests/               smoke tests (pip install pytest; python -m pytest tests)
```

---

## Local LLMs (phase 2 preview)

Phase 2 connects two `llama-server` instances from llama.cpp's Windows CUDA build. The
endpoints, ports and model paths will go in `config.yaml`, so Ollama or LM Studio can be swapped in
later. To prepare:

1. From <https://github.com/ggml-org/llama.cpp/releases>, download the Windows CUDA build
   (`llama-…-bin-win-cuda-12.x-x64.zip`) and the matching `cudart-llama-bin-win-cuda-12.x-x64.zip`.
   Extract both into `society_sim\llama\`.
2. Download the GGUF models into `society_sim\models\`:
   - Citizens: `Qwen3-1.7B-Q8_0.gguf` from <https://huggingface.co/Qwen/Qwen3-1.7B-GGUF>
     (or `Qwen3-0.6B-Q8_0.gguf` from <https://huggingface.co/Qwen/Qwen3-0.6B-GGUF> for more speed).
   - Game Master: `Qwen3-4B-Q4_K_M.gguf` from <https://huggingface.co/Qwen/Qwen3-4B-GGUF>.
3. Both fit easily in 12 GB alongside their KV caches (about 1.8 GB + 2.5 GB of weights). `start.bat`
   already has the two server lines, commented out; phase 2 enables them.

---

## Troubleshooting

- **Port already in use:** `python run.py --port 8800`.
- **Dashboard shows “Disconnected”:** the Python process stopped; check the console or `data\logs\sim.log`.
- **Windows Firewall prompt:** not needed. The server only binds to 127.0.0.1, so you can deny it.
- **Slow at large populations:** use a longer tick interval or fewer months per tick. Phase 5 adds
  performance tuning.
