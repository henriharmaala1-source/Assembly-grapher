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

## Install & run (Windows 11)

1. **Download** the project:
   [Download ZIP](https://github.com/henriharmaala1-source/Assembly-grapher/archive/refs/heads/ccr-f86bc37b-ces5kf.zip)
   (or *Code → Download ZIP* on GitHub). Right-click the ZIP, choose *Extract All…*, and open the
   `society_sim` folder inside.
2. **Double-click `start.bat`.**

That's it. The first run sets everything up by itself (a few minutes, mostly downloading; internet needed only once):

- finds Python 3.10–3.14 on your PC, or installs Python 3.12 automatically (via `winget`),
- creates a private environment in `.venv\` and installs the packages,
- downloads llama.cpp and the two local language models (about 4.5 GB),
- starts the simulation and opens the dashboard in your browser.

Later runs start in a few seconds and work fully offline. To stop, close the black console window.

> If Windows shows **“Windows protected your PC”** (SmartScreen, common for downloaded `.bat`
> files), click **More info → Run anyway**.
>
> If automatic Python installation fails (for example, `winget` is missing), the script opens
> python.org. Install Python 3.12 there, tick **“Add python.exe to PATH”**, then double-click
> `start.bat` again.

Everything is created inside the `society_sim` folder. To uninstall, delete the folder (and Python,
if the script installed it, from *Settings → Apps*).

### Options

`start.bat` passes options through, for example from a terminal in the folder:

```powershell
.\start.bat --population 2000 --seed 7   # bigger world, different seed
.\start.bat --headless 600               # 50 years without GUI, prints a summary and writes a CSV
```

If port 8765 is busy, the next free port is used automatically. Saves go to `data\saves\`,
CSV exports to `data\exports\`, and logs to `data\logs\`.

<details><summary>Manual setup (optional, for developers)</summary>

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1          # if blocked: Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
pip install -r requirements.txt
python run.py
```
</details>

---

## The dashboard

| Area | What it does |
|---|---|
| **Top bar** | Play / pause / step (Space and → also work), speed, *time per tick* (1, 3, 6 or 12 months), snap election, save/load, CSV export, new world (population and seed), regime status. |
| **Map** | Bottom of the left column, compact (⤢ to enlarge). Agents as dots in five regions, sized by wealth. Colour by party, ideology, employment status, trust, satisfaction, religiosity, online life, generation, protest participation or a chosen trend. Scroll to zoom, drag to pan; zoom in or tick *Links* to see the social network; hover over an agent to see their friends. Click an agent to inspect them. |
| **KPIs and parliament** | Population, growth, unemployment, inflation, approval, Gini, debt, polarization, policy rate and crime, plus the seat bar showing the governing coalition. |
| **Leaders & regime** | Democracy index and its four institutions (press, courts, fair elections, civil liberties), corruption, and each party leader. Leaders' agendas are **secret** until exposed. Tick **👁 Reveal secrets** (god mode) to see them, change them, force an exposé or replace a leader. |
| **Charts, Economy & politics** | GDP per capita, unemployment/inflation/rate, inequality, approval and trust, party vote intention, polarization (dispersion and bimodality), public finances, population and crime, democracy and corruption. |
| **Charts, Society & trends** | Trend adoption, religiosity/online/civic life, happiness and loneliness, generations, average values on all 7 issues, fertility and age, education/cities/migrants, protests. |
| **✨ Describe anything** | Top of the Modifiers tab: type any event, product, idea or policy; the Game Master LLM turns it into effects (see *Local LLMs*). |
| **🏛 Politics** | Campaign phase and momentum, manifestos, speeches, TV debate, focus-group votes with quotes, coalition agreement and budgets (each tagged LLM or rules). |
| **💬 Talk** | Live conversations between agents, LLM server status, the conversations-per-tick budget and an LLM on/off switch. |
| **⚡ Modifiers** | Inject shocks with adjustable strength and duration: pandemic, market crash, energy/inflation shock, major war, global recession, natural disaster, refugee wave, government scandal, technology boom, crime wave. Toggle random events. Start or suppress social trends. |
| **⚖ Policy** | Sliders for every policy lever. Manual changes override the government until the next election. |
| **👤 Agent** | Persona, numbers, opinions (with self-interest pulls), personality, trends followed, family (clickable). |
| **💰 Wealth** | Chart page: wealth shares (top 1/10%, middle 40%, bottom 50%), Lorenz curve, text histogram, who-owns-what by age/archetype/region/education, median vs average, Gini and debt, home ownership and real house prices, income sources, and a 5×5 mobility table. The map has a *Wealth* colour mode too. |
| **🏘 Districts & power** | Chart page: a pixel-art city with every district and what is built there, district details (land prices, rent, residents by wealth, local budget, last council vote: share of residents vs share of the say), build or demolish anything, who has the say (votes, donations, councils, lobbying) for the richest 10% vs the poorer half, party war chests, segregation, rents and displacement, and a log of local decisions. The map has a *District* colour mode (land value). |
| **🙏 Faith & movements** | Chart page: every faith and radical movement citizens have founded (founder, creed, tenets, stance, size, militancy, incidents, arrests, endorsements, secrets in god mode), what became of people you injected suffering into, and charts of the religious landscape, secularisation, radical membership and political violence. Map modes *Faith* and *Movement*. |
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

## 📣 Live

At the very top left, the **Live** stage shows **one message at a time**, about 3 seconds each (2, 3, 5
or 8 s; ⏸ pauses, ⏭ skips): a citizen's private thought, a conversation line followed by the reply, a
diary entry from the two lives, or big news. Each message shows the speaker's pixel portrait; click the
name to inspect them. It cycles fairly between thoughts, conversations and diaries, puts big news in
between, and keeps only a few messages waiting, so it never falls behind or floods the screen. Big
news goes here instead of pop-ups.

## 👥 Two lives

At the top left, two contrasting citizens are followed through everyday life. Each has a **pixel-art
portrait drawn by the program itself** (no image files): age and grey hair, clothes that match their job
(hi-vis vest and hard hat at the factory, suit and tie, flannel and cap, apron, cardigan…), little personal
touches (a cross, a leaf badge, glasses, a phone), a party pin, a face that shows their mood, and a
background showing where today's diary entry happens (home, factory, farm, café, church, protest…).
Every couple of months they write a short **diary entry about ordinary life** — work, family, money,
health, small joys and worries (citizen LLM, or templates). **Life events** are picked up automatically:
a new job or a layoff, moving in together, a child born, a move, retirement, a partner's death, joining a
protest, a new hobby or trend. If one of them dies or emigrates, the panel switches to their grown child
or someone new. Use **🔀 Someone else**, or **📌 Follow** in any agent's inspector.

## Following what happens

- **📰 Front page** (top of the middle column): a one-line situation summary (government, economy,
  crises, protests, trends, upcoming election), the latest big headline, recent important events, a
  citizen's quote, and today's front pages of the five newspapers.
- **The simulation keeps running.** Big news plays on the 📣 Live stage. If you want time to read, tick
  **Brief pause on big news**: it pauses for a few seconds on elections, new governments and crises, then
  continues by itself (`time.major_pause_seconds` in `config.yaml`). Press ⏸ yourself to stop for good.
  The default speed is 1.5 s per simulated month.
- **News feed** shows *Important* items by default; switch to *Everything* for the full log.
- **📅 Year in review** every January.
- **Chart pages:** 📈 Economy (key-figures table: now, 1 year ago, 10 years ago; real GDP index and per
  person; growth; what GDP is made of; jobs by sector; wages and productivity; inequality; public
  finances), 🏛 Politics (polls, approval, polarization, democracy, protests, media audiences),
  🫂 Society (trends, social fabric, wellbeing, generations, family, education), and
  🧠 Opinions & voices (what people are thinking with their mood; live opinion distributions per
  issue; consensus by issue; what people care about; average values; public mood).

## 💰 How wealth is simulated

Every adult has a net wealth (it can be negative). Each month:

1. **Saving.** Income minus consumption is added to wealth. Poorer households spend nearly all their
   income; richer ones save a larger share. People also spend part of their wealth, and the rich spend
   a smaller fraction of theirs.
2. **Returns grow faster than wealth.** Capital income rises faster than proportionally with wealth
   (∝ wealth^1.6), because the rich hold higher-yield assets.
3. **Investment luck.** Richer households' financial wealth (excluding their home) gets random good and
   bad years, so fortunes are made and lost. This multiplicative randomness produces the long tail at
   the very top.
4. **Housing.** Renters buy a first home once they have a 20% deposit. A house-price index follows wages
   and real interest rates, with noise, and owners gain or lose with it. Elderly owners sell.
5. **Bad luck and debt.** Unexpected expenses (car, health, repairs) hit poorer households harder. Negative
   wealth is consumer debt at the policy rate plus 6%.
6. **Death and inheritance.** A partner inherits tax-free. Otherwise estates pass on minus the
   **inheritance tax** above 2× the average wage.
7. **Wealth tax.** An annual tax on wealth above 10× the average wage (⚖ Policy, 0–4%). The rich are a little
   more likely to emigrate while it is in force.

With default settings it settles at a wealth Gini of about 0.56–0.61. The top 1% own 10–17%, the top 10%
about 40% and the bottom half about 10%. 6–12% of adults are in debt and about 60–70% own a home. A 2%
wealth tax plus a 50% inheritance tax cuts the top 1% share to about 9%. Left-leaning governments raise
both taxes and right-leaning ones cut them.

## 🏘 Districts, local democracy and money power

Each region has four districts. Citizens shape them with their votes and their money:

* **Where people live.** Every district has a land-value index (house prices and rents relative to the
  national average). It rises when residents earn more, when attractive things are built and when the
  district is crowded. Owners gain or lose with it. Renters pay more in expensive districts, and when rent
  eats too much of their income they are **pushed out**. People move toward districts that suit their
  wealth, family and tastes (and toward vacancies); young adults leave home. Richer households cluster,
  which shows up as **segregation**.
* **Local democracy.** Residents pay a small local tax into the district budget; part of it is pooled
  nationally and shared per head (⚖ *District funding pooled nationally*). Once a year each council votes:
  a public school, clinic, park, tram stop, police station, community centre or affordable housing, or
  cutting local taxes. Everyone's preference comes from their own situation: parents want schools,
  the elderly and sick want clinics, renters want affordable housing, environmentalists want parks, the
  rich want lower taxes. Buildings cost upkeep; if a budget runs dry, one closes.
* **Money buys a say.** Votes are weighted by influence: one person, one vote, plus extra weight that grows
  with wealth (donations, time, connections), scaled by civic engagement. The weight of money falls with
  **campaign finance limits** and rises with corruption and weak democracy. When the majority wanted one
  thing and the wealth-weighted vote chose another, the news says so (💰).
* **Building with wealth.** The richest 10% finance private projects: luxury flats, gated communities,
  private schools and clinics, golf clubs, office towers, malls and factories. Developers go where it pays
  (rich or gentrifying districts for luxury, cheap industrial districts for factories). Residents vote on
  planning permission, owners for (land goes up) and renters against (rents go up), again weighted by
  influence. When a district is full, a park or affordable housing block can be demolished for the new project.
* **What buildings do.** Clinics raise health, private clinics only for those who can pay. Schools raise
  local children's chance of university, private schools only for rich families' children. Parks, malls,
  community centres and golf clubs raise happiness (golf only for the rich). Gated communities make the
  rich feel safer and everyone else trust less. Tram stops, factories and offices help residents find jobs.
  Factories cost health and happiness, and affordable housing lets poorer families stay.
* **National power.** Supporters donate to their party, mostly the rich, up to the limit. War chests pay
  for campaigning, which shifts votes; strict limits add public funding by vote share. The richest 10%
  lobby, pulling government targets for taxes, benefits, the minimum wage, finance limits and district
  pooling toward their wishes. The pull grows with wealth concentration and corruption. Richer people
  also vote more often.

The power panel adds this up. With default settings, the richest 10% typically hold about 25% of political
power (about 2.5× their numbers): about 60% of donations, about 16% of council say and 12% of votes cast.
The poorer half hold about 33% (0.67×).

## 🙏 Faiths, ✊ radical movements and 😢 suffering

**Religions.** The country starts with an established church (most people are nominal members), a small free
church and a newcomers' faith. Over time citizens found new ones: revival churches, spiritual circles,
prosperity churches and doomsday cults. Founding is more likely when people are lonely, unhappy or living through
a crisis. The founder is a charismatic seeker from the population, and the LLM, when it is on, names the faith
and writes its creed and tenets. Faiths spread through friendships to people who are seeking (unhappy, lonely,
aggrieved, recently hit by hardship) and whose values fit. Members become more religious and take on the faith's
values. They are happier, more civic and have more children, and they befriend each other. They tithe: most of
it goes as charity to poorer members, and the rest builds temples in districts. A large, strict faith tells its
members how to vote. Some new faiths are secretly exploitative cults whose founder pockets the donations until a
free press exposes them. When a founder dies, rival successors can split the faith. Children inherit their
parents' faith, and many drop it as young adults.

**Radical movements.** When grievance builds up (unemployment, falling incomes, distrust, suffering), activists
found revolutionary-left, ultranationalist, eco-radical, separatist or anti-system groups. Members' views are
pulled to the extremes and their trust falls. A group grows from a fringe group into a movement that marches,
and if grievance stays high, even a small cell can turn **militant**. Militant groups riot, sabotage and attack
(immigrants, the rich, factories or the state), which raises crime and security fears. In a democracy the police
arrest leaders, which often splits the group. Authoritarian regimes ban them, which drives them underground and
erodes civil liberties. A large non-violent movement can become a **party**, and established parties drift
toward a big movement's demands.

**Inject suffering** (⚡ Modifiers). Pick how many people and what happens to them: job loss, debt, illness,
eviction, grief, discrimination, or everything at once. You can choose where (anywhere, the poorest, a region or a
district) or bring them in as new arrivals. Their hardship lasts about three years, and recruiters from faiths
and movements seek them out. The page tracks each group: how many died or left, radicalised, found a new faith,
protest or recovered, and where they went.

You can also **found your own** faith or movement: describe the beliefs in plain words, set the fervour, and
optionally make the selected citizen its founder.

## Terminal look

The dashboard uses a green-phosphor terminal theme with monospace text, box-drawing headers and
text-mode bar charts. It uses Windows' built-in Cascadia Mono or Consolas font, so nothing is downloaded.

## 🛒 Consumer markets and innovation

Six markets: groceries, home energy, transport, phones & gadgets, entertainment, fashion. They start
with fictional brands, some made in the country (🏠) and some imported (🌐), each with a price, a
quality and a green score. **Every adult owns one product per market** and re-chooses at a realistic
pace (a phone every ~2.5 years, a car every ~8, the grocery store every few months). Choices weigh
quality against price (the poorer are more price-sensitive and can't afford premium goods), green
values against the green score, novelty (the young, online and open-minded), what friends own, habit,
and **who the product suits**: city people favour transit and e-bikes, rural families need cars, older
people stick with cable TV and papers, the young stream. Environment spending works as a green subsidy.

**Innovation:** new products are invented over time, more often when technology, education, investment
and startup culture are strong. They're more likely to be home-made when the tech sector and education
are strong; otherwise imports win. New products start premium and get cheaper as they spread; old ones
age and are discontinued. With the LLM, the Game Master names each invention and writes its tagline.

**Effects:** domestic makers' sales shift jobs toward their sector, imports leak demand abroad (both
fade as the economy adapts), electric cars and heat pumps improve the environment, and owning better
and newer products nudges happiness. Agents' prompts include what they own.

**In the dashboard:** the 🛒 Markets tab shows each market with share bars and product details, recent
launches, an innovation-pace slider, and **💡 Launch a product** (market, name, what it is, maker,
home-made or imported, price, quality, green score, tagline). The 🛒 Markets chart page shows market
shares over time and green adoption, the map has a *Product* colour mode, and the inspector lists what
each person owns.

## 🌱 Plant a politician

In the 🏛 Politics tab, open **Plant a politician**:

- **Who:** a name (or random), gender, age, charisma, competence and, if you like, a **secret agenda**
  (corrupt, captured by donors, authoritarian). The agenda stays hidden from voters until a free
  press exposes it.
- **Where:** take over an existing party as its leader (its platform moves clearly toward your ideas;
  supporters who disagree become less loyal), or **found a new party** with its own name, short name
  and colour. A new party starts with launch buzz but little name recognition; that handicap fades
  over about 18 months.
- **Campaign ideas in plain words**, for example "Free public transport paid by a tax on private jets.
  More police in the cities. Lower taxes for small shops." The Game Master LLM turns them into
  positions on all 7 issues, three priorities, a slogan, a pitch and concrete policy promises (without
  the LLM, a keyword reader does it). **Preview** shows the platform first.

Your politician then campaigns: the ideas feed their manifestos, speeches (shown on the 📣 Live stage
with a pixel portrait) and TV debates. If they get into government, their promises go into the
coalition agreement. Planted leaders carry a 🌱 badge in the Leaders panel.

## Game Master, media and agents' thoughts

- **🎲 Autonomous Game Master.** About once a year (adjustable, or press *Surprise me*), the Game Master
  looks at the situation and recent news and invents a plausible next event: a factory closure when
  unemployment is high, a leak when the government is unpopular, a viral startup, a storm, good news
  too. It then compiles that event into effects. Its events never change policy directly.
- **📰 Media.** Five outlets with different slants (centre-right broadsheet, left union paper,
  nationalist tabloid, progressive online site, public broadcaster). People read what agrees with
  them, so the young go online and older people watch the broadcaster. Each month the most important
  event is framed by every outlet. This raises the issue's salience for its readers, pulls readers who
  are already close toward its slant, and makes them trust the government more or less. If press
  freedom collapses, the broadcaster becomes a government mouthpiece and critical papers are shut down.
  Colour the map by *Media* to see the audiences.
- **🗣 Thoughts.** Each tick, a few agents (more often those hit by events) voice a private thought with
  a mood and a main concern. Their moods feed back into grievance and trust. You'll find them in the
  🧠 page, on the front page and in the agent inspector.

## Configuration (`config.yaml`)

The most useful settings:

- `seed`: fixed seed for reproducible runs (`null` for random).
- `population.initial`: 200 by default; 2,000+ works (about 27 ms per simulated month for the numbers).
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
  start.bat            Windows launcher (sets itself up on first run)
  setup.ps1            one-time setup used by start.bat
  sim/                 world state, engine, shocks, history, config
  agents/              population store, personas, demography, social network, opinion dynamics
  economy/             sectors, labour market, taxes & transfers, macro loop
  politics/            parties, elections, government/coalitions, policy levers, leaders, regime, money & power
  society/             social trends, culture, wellbeing, protests, generations, districts, faiths & movements
  llm/                 LLM client, server download/launch, prompts, conversations, Game Master
  gui/                 FastAPI + WebSocket server, static dashboard with bundled Chart.js
  tests/               smoke tests (pip install pytest; python -m pytest tests)
```

---

## Local LLMs

Two local `llama-server` instances (llama.cpp) run alongside the simulation:

| Role | Model | Used for |
|---|---|---|
| Citizens | Qwen3-1.7B (Q8_0, 1.8 GB), 8 parallel slots | conversations between agents |
| Game Master | Qwen3-4B (Q4_K_M, 2.5 GB), 2 slots | turning your descriptions into effects |

**First run:** `start.bat` downloads the llama.cpp Windows CUDA build from GitHub and both models from
Hugging Face (about 4.5 GB, once, with resume if interrupted) into `llama\` and `models\`. It then
starts both servers in the background and stops them when you close the simulation. Together they use
roughly 8 GB of the RTX 4070's 12 GB.

**How the LLMs are used** (the numbers are always plain Python):
- **Conversations.** Each tick, up to `conversations_per_tick` pairs of friends talk about an issue
  where they disagree or something just happened to them. The prompt gives each person their own
  numbers, grievances, memory and an explicit self-interest line (for example, "a 5-point tax rise would
  cost YOU 2.1k a year"). The model writes both lines and labels each reaction (*hardened, unmoved,
  slightly persuaded, persuaded*). The labels move opinions through bounded-confidence rules, so far-apart
  views barely move. Each person keeps a short rolling memory. Conversations run in the background, so
  the simulation never waits for the GPU.
- **✨ Describe anything** (Modifiers tab). Type an event, product, idea or policy in plain words. The
  Game Master compiles it into a validated plan: temporary effects on the economy, health, migration,
  crime and opinion; shifts in sector demand; a one-off wealth hit for a region; policy changes; and/or
  a product or movement that spreads through the social network. Use *Preview* to see the plan first.

- **Elections and government.** Eight months before each election, every party writes a manifesto
  (slogan, pitch, priorities, concrete promises). Its positions can shift the party platform, but only a
  little, so parties keep their identity, and a leader's secret agenda quietly colours it. In the last
  six months leaders give speeches aimed at a region or voter group. Speeches raise the issue's
  importance for that audience, win over nearby voters, can attack a rival, and build momentum; angry
  rhetoric pushes distant voters away. A TV debate is judged by the Game Master and blended with each
  leader's charisma. A month before the vote, a **focus group** of about 40 real agents reads the
  manifestos and debate and votes in character, with quotes shown in the 🏛 Politics tab. Where they
  differ from the rule model, a small, capped correction is applied to the national vote. After the
  election the Game Master writes the coalition agreement, and every year a budget that responds to the
  economy goes to a parliamentary vote. Both stay within a band around what the coalition's platforms
  imply. Without an LLM, all of this runs on rule-based templates.

**Robustness.** Replies are constrained to a JSON schema, validated and clamped, retried once, and
otherwise replaced by rule-based fallbacks (template conversations, a keyword event compiler). If a
server is unreachable, the GUI says so and the simulation keeps running on numbers. Identical prompts
are cached, and every call is logged to `data\logs\llm_calls.jsonl`.

**Switching to Ollama or LM Studio** (no code changes), in `config.yaml`:

```yaml
llm:
  citizen: { base_url: http://127.0.0.1:11434/v1, model: "qwen3:1.7b" }   # Ollama
  gm:      { base_url: http://127.0.0.1:11434/v1, model: "qwen3:4b" }
  servers: { autostart: false }
```

For LM Studio, use `http://127.0.0.1:1234/v1` and the model names it shows. Run with `--no-llm`
(or untick *Use local LLMs* in the 💬 Talk tab) for numbers only. On a GPU with less memory, set
`llm.servers.citizen.file/url` to Qwen3-0.6B, or lower the `ctx` and `parallel` values.

---

## Troubleshooting

- **Setup failed halfway:** just double-click `start.bat` again; it repairs or redoes the setup.
- **Start from scratch:** delete the `.venv` folder and double-click `start.bat`.
- **LLM pill is red ("unreachable"):** see `data\logs\llama-citizen.log` / `llama-gm.log`. A download
  that keeps failing can be done by hand: put the files from `config.yaml` (`llm.servers`) into
  `models\` and llama.cpp into `llama\`.
- **Dashboard shows “Disconnected”:** the Python process stopped; check the console or `data\logs\sim.log`.
- **Windows Firewall prompt:** not needed. The server only binds to 127.0.0.1, so you can deny it.
- **Slow with the LLMs on:** lower *conversations / tick* in the 💬 Talk tab, or `thoughts_per_tick` in `config.yaml`.
- **❓ in the top bar** explains every part of the screen.
