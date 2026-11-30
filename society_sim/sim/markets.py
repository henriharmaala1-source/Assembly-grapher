"""Consumer markets and product innovation.

Six markets; every adult owns one product per market and re-chooses at a market-specific pace with a
logit choice: quality vs price (the poor are more price-sensitive and can't afford premium goods), green
values vs the product's eco score, novelty appeal, what friends own and habit. New products are invented
over time (more often with technology, education, investment and startup culture), start premium and get
cheaper as they spread (learning curve); old products age and are discontinued.

Links back to the economy: domestic makers' sales shift sector demand (jobs), imports leak abroad, green
adoption improves the environment, and owning good new products nudges happiness.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from sim.constants import I_ENV, O

MARKETS = {
    "food": dict(label="Groceries", icon="🛒", replace_months=3, kinds=["discount store", "organic grocer", "meal-kit service",
                 "plant-based range", "farm co-op", "delivery app"], eco_drift=0.25, sector="services"),
    "energy": dict(label="Home energy", icon="🔥", replace_months=120, kinds=["heat pump", "home battery", "smart thermostat",
                   "solar roof", "district heating plan"], eco_drift=0.5, sector="manufacturing"),
    "transport": dict(label="Transport", icon="🚗", replace_months=96, kinds=["electric car", "e-bike", "e-scooter", "car-share plan",
                      "hydrogen van", "folding e-bike"], eco_drift=0.5, sector="manufacturing"),
    "phones": dict(label="Phones & gadgets", icon="📱", replace_months=30, kinds=["phone", "foldable phone", "smart glasses",
                   "smartwatch", "AI pendant"], eco_drift=0.1, sector="tech"),
    "media": dict(label="Entertainment", icon="📺", replace_months=12, kinds=["streaming service", "VR headset", "AI companion app",
                  "game console", "podcast network"], eco_drift=0.05, sector="services"),
    "fashion": dict(label="Fashion", icon="👕", replace_months=8, kinds=["label", "rental wardrobe", "repair service",
                    "sportswear line", "upcycled brand"], eco_drift=0.3, sector="manufacturing"),
}
MARKET_KEYS = list(MARKETS)
COLORS = ["#4cc9f0", "#f72585", "#ffd166", "#06d6a0", "#8338ec", "#fb5607", "#3a86ff", "#90be6d", "#ff70a6", "#e9c46a",
          "#00bbf9", "#c77dff"]

# name, maker, domestic, sector, price, quality, eco
INITIAL = {
    "food": [("Kvik Discount", "Kvik", True, "services", 0.8, 0.45, 0.2), ("Grønn Organic", "Grønn Farms", True, "agriculture", 1.35, 0.65, 0.9),
             ("MegaMart", "MegaMart Intl", False, "services", 0.85, 0.5, 0.3)],
    "energy": [("Gas boiler", "Thermex Intl", False, "manufacturing", 1.0, 0.5, 0.1), ("Nordvarm heat pump", "Nordvarm", True, "manufacturing", 1.5, 0.7, 0.8),
               ("Helio solar + battery", "Helio Intl", False, "tech", 1.8, 0.6, 1.0)],
    "transport": [("Petrol car", "Autoco Intl", False, "manufacturing", 1.0, 0.55, 0.1), ("Zentra EV", "Zentra Motors Intl", False, "manufacturing", 1.6, 0.7, 0.85),
                  ("Veldbike e-bike", "Veldbike", True, "manufacturing", 0.4, 0.4, 0.9), ("Transit pass", "Veldmark Transit", True, "public", 0.3, 0.35, 0.8)],
    "phones": [("Orbis Phone", "Orbis Intl", False, "tech", 1.6, 0.75, 0.3), ("Zephyr S", "Zephyr Intl", False, "tech", 1.1, 0.65, 0.3),
               ("Veld One", "Veldtek", True, "tech", 0.7, 0.5, 0.4)],
    "media": [("Cable TV", "Veldnet", True, "services", 1.0, 0.4, 0.3), ("StreamBox", "StreamBox Intl", False, "services", 0.8, 0.65, 0.3),
              ("Radio & papers", "Veldmark Press", True, "services", 0.5, 0.4, 0.4)],
    "fashion": [("Fast fashion", "Rapido Intl", False, "manufacturing", 0.6, 0.35, 0.1), ("Aurwool", "Aurwool", True, "manufacturing", 1.4, 0.7, 0.6),
                ("Second-hand", "ReWear", True, "services", 0.4, 0.4, 1.0)],
}
# who each product suits (weights on: young, urban, rich, green, family, rural, online)
FIT = {
    "Kvik Discount": dict(rich=-1.0, family=0.5), "Grønn Organic": dict(rich=0.8, green=1.0, urban=0.3),
    "MegaMart": dict(family=0.6, rural=-0.2),
    "Gas boiler": dict(rural=0.4, green=-0.5), "Nordvarm heat pump": dict(rich=0.5, green=0.8, rural=0.3),
    "Helio solar + battery": dict(rich=1.0, green=1.0, rural=0.4),
    "Petrol car": dict(rural=1.5, family=0.8, green=-0.8), "Zentra EV": dict(rich=1.2, green=1.0, family=0.4),
    "Veldbike e-bike": dict(urban=0.8, young=0.5, green=0.6), "Transit pass": dict(urban=1.5, rich=-0.5, rural=-1.5, young=0.4),
    "Orbis Phone": dict(rich=1.0, young=0.6), "Zephyr S": dict(young=0.3), "Veld One": dict(rich=-0.6, young=-0.4),
    "Cable TV": dict(young=-1.2, family=0.4), "StreamBox": dict(young=1.2, online=0.8), "Radio & papers": dict(young=-1.5, rural=0.6),
    "Fast fashion": dict(young=0.8, rich=-0.6, green=-0.6), "Aurwool": dict(rich=1.0, rural=0.3), "Second-hand": dict(green=1.0, rich=-0.5, young=0.4),
}
KIND_FIT = {
    "electric car": dict(rich=0.8, green=0.8, family=0.3), "e-bike": dict(urban=0.7, green=0.5), "e-scooter": dict(young=1.0, urban=1.0),
    "car-share plan": dict(urban=1.0, young=0.5, green=0.4), "hydrogen van": dict(rural=0.6, green=0.5), "folding e-bike": dict(urban=0.9, young=0.4),
    "heat pump": dict(green=0.8, rich=0.4), "home battery": dict(rich=0.9, green=0.6), "smart thermostat": dict(online=0.6, rich=0.3),
    "solar roof": dict(rich=0.9, green=0.9, rural=0.4), "district heating plan": dict(urban=0.9, rich=-0.3),
    "phone": dict(young=0.4), "foldable phone": dict(rich=1.0, young=0.6), "smart glasses": dict(young=0.8, online=0.8, rich=0.6),
    "smartwatch": dict(rich=0.5), "AI pendant": dict(young=0.9, online=1.0),
    "streaming service": dict(young=0.8, online=0.6), "VR headset": dict(young=1.2, online=0.8), "AI companion app": dict(online=1.2, young=0.6),
    "game console": dict(young=1.0, family=0.5), "podcast network": dict(online=0.6, young=-0.2),
    "label": dict(rich=0.5), "rental wardrobe": dict(urban=0.8, young=0.6, green=0.5), "repair service": dict(green=0.8, rich=-0.3),
    "sportswear line": dict(young=0.7), "upcycled brand": dict(green=1.0, young=0.5),
    "discount store": dict(rich=-1.0, family=0.5), "organic grocer": dict(rich=0.8, green=1.0), "meal-kit service": dict(urban=0.7, rich=0.6),
    "plant-based range": dict(green=1.0, young=0.6), "farm co-op": dict(rural=1.0, green=0.5), "delivery app": dict(urban=0.9, online=0.8, young=0.5),
}

PREFIX = ["Vel", "Nor", "Aur", "Kes", "Lumi", "Zen", "Ark", "Sol", "Ny", "Vik", "Ore", "Tal", "Fjor", "Kira", "Sal", "Liv"]
SUFFIX = ["ra", "ix", "on", "a", "is", "o", "um", "ex", "ia", "en"]
MODEL = ["One", "X", "Pro", "3", "Air", "Go", "Max", "Neo", "S", "Lite"]


@dataclass
class Product:
    id: int
    name: str
    market: str
    maker: str
    domestic: bool
    sector: str
    price: float
    quality: float
    eco: float
    launched: int
    color: str
    tagline: str = ""
    novelty: float = 0.0
    launch_price: float = 1.0
    share: float = 0.0
    peak: float = 0.0
    active: bool = True
    low_months: int = 0
    milestones: set = field(default_factory=set)
    planted: bool = False
    fit: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return dict(id=self.id, name=self.name, market=self.market, maker=self.maker, domestic=self.domestic, sector=self.sector,
                    price=round(self.price, 2), quality=round(self.quality, 2), eco=round(self.eco, 2), launched=self.launched,
                    color=self.color, tagline=self.tagline, novelty=round(self.novelty, 2), share=round(self.share, 4),
                    peak=round(self.peak, 4), active=self.active, planted=self.planted)


class Markets:
    def __init__(self, sim):
        self.products: list[Product] = []
        self.owns: dict = {}          # market -> int array over population rows (product id, -1 none)
        self.baseline_sector: dict = {}
        self.sector_factor: dict = {}
        self.import_adj = 0.0
        self.green = 0.0
        self.green0 = None
        self.jobs: list = []
        self.inflight: set = set()
        self.next_job = 1
        self.launches: list = []
        for m, items in INITIAL.items():
            for name, maker, dom, sec, price, q, eco in items:
                self._new(sim, m, name, maker, dom, sec, price, q, eco, novelty=0.0)

    # ------------------------------------------------------------------ job protocol (LLM naming of innovations)
    def queue(self, kind: str, **data) -> None:
        self.jobs.append(dict(id=self.next_job, kind=kind, **data))
        self.next_job += 1

    def take_jobs(self) -> list:
        jobs, self.jobs = self.jobs, []
        self.inflight.update(j["id"] for j in jobs)
        return jobs

    def process_sync(self, sim) -> None:
        for job in self.take_jobs():
            self.apply(sim, job, None)

    # ------------------------------------------------------------------ products
    def _new(self, sim, market, name, maker, domestic, sector, price, quality, eco, novelty=1.0, tagline="", planted=False,
             fit=None) -> Product:
        pid = len(self.products)
        p = Product(pid, name, market, maker, bool(domestic), sector, float(price), float(quality), float(np.clip(eco, 0, 1)),
                    sim.month, COLORS[pid % len(COLORS)], tagline=tagline, novelty=novelty, launch_price=float(price), planted=planted,
                    fit=dict(fit if fit is not None else FIT.get(name, {})))
        self.products.append(p)
        return p

    def in_market(self, m: str, active_only: bool = True) -> list[Product]:
        return [p for p in self.products if p.market == m and (p.active or not active_only)]

    def ensure_owns(self, sim) -> None:
        n = sim.pop.capacity
        for m in MARKET_KEYS:
            arr = self.owns.get(m)
            if arr is None:
                self.owns[m] = np.full(n, -1, dtype=np.int64)
            elif len(arr) < n:
                self.owns[m] = np.concatenate([arr, np.full(n - len(arr), -1, dtype=np.int64)])

    def gen_name(self, rng, market: str) -> tuple[str, str]:
        kind = MARKETS[market]["kinds"][int(rng.integers(len(MARKETS[market]["kinds"])))]
        brand = PREFIX[int(rng.integers(len(PREFIX)))] + SUFFIX[int(rng.integers(len(SUFFIX)))]
        return f"{brand} {MODEL[int(rng.integers(len(MODEL)))]}", kind

    def innovate(self, sim, market: str, forced: dict | None = None) -> None:
        """Queue (or create) an innovation; the LLM names it when available."""
        rng, econ = sim.rng, sim.econ
        active = self.in_market(market)
        best = max((p.quality for p in active), default=0.5)
        st = sim.pop.status[sim.pop.alive_idx()]
        sec = sim.pop.sector[sim.pop.alive_idx()]
        emp = max((st == 2).sum(), 1)
        tech_share = float(((st == 2) & (sec == sim.sector_names.index("tech"))).sum() / emp)
        dom_p = float(np.clip((0.3 + 2.0 * tech_share) * econ.edu_quality + 0.4 * sim.society.trends["startup_culture"].share, 0.1, 0.85))
        if MARKETS[market]["sector"] in ("services",):
            dom_p = min(0.9, dom_p + 0.25)
        spec = forced or dict(
            market=market, domestic=bool(rng.random() < dom_p), quality=float(best + rng.uniform(0.1, 0.3)),
            price=float(rng.uniform(1.2, 1.9)), eco=float(np.clip(rng.uniform(0, 1) * 0.6 + MARKETS[market]["eco_drift"]
                                                                  + 0.002 * sim.month / 12, 0, 1)))
        name, kind = self.gen_name(rng, market)
        spec.setdefault("name", name)
        spec.setdefault("kind", kind)
        self.queue("innovation", spec=spec)

    def apply(self, sim, job: dict, results) -> None:
        self.inflight.discard(job["id"])
        res = results[0] if isinstance(results, list) and results else results
        spec = dict(job["spec"])
        if isinstance(res, dict) and res.get("name"):
            spec["name"], spec["tagline"] = res["name"][:40], res.get("tagline", "")[:140]
            if res.get("maker"):
                spec["maker"] = res["maker"][:40]
        self.launch(sim, spec)

    def launch(self, sim, spec: dict) -> Product:
        m = spec["market"]
        dom = bool(spec.get("domestic", True))
        maker = spec.get("maker") or (spec["name"].split()[0] + (" Intl" if not dom else ""))
        sector = spec.get("sector") or MARKETS[m]["sector"]
        fit = dict(KIND_FIT.get(spec.get("kind", ""), {}))
        for k, v in (spec.get("fit") or {}).items():
            fit[k] = float(v)
        if spec.get("price", 1.3) > 1.5:
            fit["rich"] = fit.get("rich", 0) + 0.5
        p = self._new(sim, m, spec["name"], maker, dom, sector, spec.get("price", 1.3), spec.get("quality", 0.7),
                      spec.get("eco", 0.5), novelty=1.0, tagline=spec.get("tagline", ""), planted=bool(spec.get("planted")), fit=fit)
        kind = spec.get("kind", "")
        where = "made in " + sim.cfg["country_name"] if dom else "imported"
        text = f"{MARKETS[m]['icon']} New {kind or MARKETS[m]['label'].lower()}: {p.name} by {p.maker} ({where})" + (f" — “{p.tagline}”" if p.tagline else "")
        sim.add_event("market", text, level=2)
        self.launches = (self.launches + [dict(date=sim.date_str(), month=sim.month, product=p.id, name=p.name, market=m,
                                               maker=p.maker, domestic=dom, tagline=p.tagline, kind=kind)])[-20:]
        if dom:
            s = sim.econ.sectors
            if sector in s.names:
                s.tech[s.names.index(sector)] *= 1.003  # a domestic innovation lifts its industry
        return p

    # ------------------------------------------------------------------ choices
    def _choose(self, sim, market: str, idx: np.ndarray) -> None:
        pop, rng = sim.pop, sim.rng
        prods = self.in_market(market)
        if not prods or len(idx) == 0:
            return
        price = np.array([p.price for p in prods])
        eco = np.array([p.eco for p in prods])
        subsidy = 1 - np.clip(4 * (sim.policy["spend_environment"] - 0.01), -0.1, 0.25) * eco
        eff_price = price * subsidy * (1 + 0.5 * (sim.policy["vat"] - 0.2))
        qual = np.array([p.quality for p in prods])
        nov = np.array([p.novelty for p in prods])
        pct = pop.income_pct[idx]
        sens = 1.0 * (1.3 - pct)
        eco_pref = 0.9 * pop.issues[idx, I_ENV]
        nov_pref = 0.8 * (pop.big5[idx, O] - 0.5) * 2 + 0.6 * (pop.age[idx] < 35) + 0.4 * pop.online[idx]
        afford = 0.6 + 1.6 * pct + 0.4 * (pop.wealth[idx] > np.median(np.maximum(pop.wealth[idx], 0)))
        own = self.owns[market][idx]
        ids = np.array([p.id for p in prods])
        urban = np.array([r["urban"] for r in sim.regions])[pop.region[idx]]
        kids = np.zeros(len(idx))
        if pop.n:
            par = np.concatenate([pop.view("mother"), pop.view("father")])
            child = np.concatenate([(pop.view("alive") == 1) & (pop.view("age") < 18)] * 2)
            cnt = np.bincount(par[child & (par >= 0)], minlength=pop.n)
            kids = (cnt[idx] > 0).astype(float)
        feats = dict(young=np.clip((40 - pop.age[idx]) / 20, -1, 1), urban=(urban - 0.5) * 2, rural=(0.5 - urban) * 2,
                     rich=(pct - 0.5) * 2, green=pop.issues[idx, I_ENV], family=kids, online=(pop.online[idx] - 0.5) * 2)
        fitU = np.zeros((len(idx), len(prods)))
        for j, p in enumerate(prods):
            for k, w in p.fit.items():
                if k in feats:
                    fitU[:, j] += w * feats[k]
        U = (3.0 * qual[None, :] - sens[:, None] * np.log(eff_price)[None, :] + eco_pref[:, None] * eco[None, :]
             + nov_pref[:, None] * nov[None, :] - 2.0 * (eff_price[None, :] > afford[:, None])
             + 0.6 * (own[:, None] == ids[None, :]) + fitU)
        # what friends own (computed on the adult network by the society module)
        soc = getattr(self, "social_mats", {}).get(market)
        if soc is not None and soc.shape[1] > int(ids.max()):
            U += 0.8 * soc[idx][:, ids]
        U += rng.gumbel(0, 0.6, U.shape)
        self.owns[market][idx] = ids[U.argmax(axis=1)]

    def _friends_own(self, sim, adults: np.ndarray) -> None:
        """Share of each adult's friends owning each product (one matrix per market)."""
        pop = sim.pop
        soc = {}
        npid = len(self.products)
        e = sim.net.edge_array()
        pos = np.full(pop.n, -1, dtype=np.int64)
        pos[adults] = np.arange(len(adults))
        if len(e):
            a_, b_ = pos[e[:, 0]], pos[e[:, 1]]
            ok = (a_ >= 0) & (b_ >= 0)
            a_, b_ = a_[ok], b_[ok]
        else:
            a_ = b_ = np.zeros(0, dtype=np.int64)
        deg = np.maximum(np.bincount(a_, minlength=len(adults)) + np.bincount(b_, minlength=len(adults)), 1)
        src = np.concatenate([a_, b_])
        dst = np.concatenate([b_, a_])
        na = len(adults)
        for m in MARKET_KEYS:
            own = self.owns[m][adults]
            o = own[dst]
            ok = o >= 0
            counts = np.bincount(src[ok] * npid + o[ok], minlength=na * npid).reshape(na, npid)
            full = np.zeros((pop.n, npid))
            full[adults] = counts / deg[:, None]
            soc[m] = full
        self.social_mats = soc

    # ------------------------------------------------------------------ monthly
    def step(self, sim) -> None:
        pop, rng = sim.pop, sim.rng
        self.ensure_owns(sim)
        adults = pop.adults_idx()
        if len(adults) == 0:
            return
        dead = np.flatnonzero(pop.view("alive") == 0)
        for m in MARKET_KEYS:
            self.owns[m][dead] = -1
        self._friends_own(sim, adults)
        for m in MARKET_KEYS:
            own = self.owns[m][adults]
            active_ids = {p.id for p in self.in_market(m)}
            orphan = np.array([o not in active_ids for o in own])
            rate = 1.0 / MARKETS[m]["replace_months"]
            mask = orphan | (rng.random(len(adults)) < rate) | (own < 0)
            self._choose(sim, m, adults[mask])
        self._update_products(sim, adults)
        self._innovation(sim)
        self._economy_links(sim, adults)

    def _update_products(self, sim, adults) -> None:
        for m in MARKET_KEYS:
            own = self.owns[m][adults]
            counts = np.bincount(own[own >= 0], minlength=len(self.products)) / max(len(adults), 1)
            for p in self.in_market(m):
                prev = p.share
                p.share = float(counts[p.id])
                p.peak = max(p.peak, p.share)
                p.novelty *= 0.97
                growth = max(p.share - prev, 0)
                p.price = max(p.launch_price * 0.6, p.price * (1 - 0.5 * growth))  # learning curve while it spreads
                p.quality *= 0.999  # slowly dated vs. the frontier
                for tag, thr, txt in (("10", 0.10, "reaches 10% of adults"), ("25", 0.25, "reaches a quarter of adults"),
                                      ("50", 0.5, "is now owned by half the country")):
                    if p.share >= thr and tag not in p.milestones and sim.month - p.launched > 0 and p.novelty > 0.01:
                        p.milestones.add(tag)
                        sim.add_event("market", f"{MARKETS[m]['icon']} {p.name} {txt}.", level=2)
                p.low_months = p.low_months + 1 if p.share < 0.01 else 0
                if p.low_months >= 18 and sim.month - p.launched > 24 and len(self.in_market(m)) > 2:
                    p.active = False
                    sim.add_event("market", f"📉 {p.name} ({p.maker}) is discontinued.", level=1)

    def _innovation(self, sim) -> None:
        rng, econ = sim.rng, sim.econ
        tech_g = float(np.mean(econ.sectors.tech_growth))
        boost = (1 + 30 * max(tech_g - 0.012, 0)) * econ.edu_quality * (1 + 2 * sim.society.trends["startup_culture"].share) \
            * (1 + 0.5 * max(sim.shocks.mods.get("tech_growth", 0), 0) * 50) * getattr(self, "frequency", 1.0)
        base = {"food": 36, "energy": 60, "transport": 48, "phones": 24, "media": 30, "fashion": 30}
        for m in MARKET_KEYS:
            if len(self.in_market(m)) >= 6 or any(j["kind"] == "innovation" and j["spec"]["market"] == m for j in self.jobs):
                continue
            if rng.random() < boost / (base[m] * 1.0):
                self.innovate(sim, m)

    def _economy_links(self, sim, adults) -> None:
        """Domestic sales lift their sector; imports leak demand; green adoption helps the environment."""
        sales_dom: dict = {}
        sales_imp = 0.0
        green_num = green_den = 0.0
        for m in MARKET_KEYS:
            for p in self.in_market(m):
                val = p.share * p.price
                if p.domestic:
                    sales_dom[p.sector] = sales_dom.get(p.sector, 0.0) + val
                else:
                    sales_imp += val
                if m in ("energy", "transport"):
                    green_num += p.share * p.eco
                    green_den += p.share
        self.green = green_num / max(green_den, 1e-9)
        if self.green0 is None:
            self.green0 = self.green
            self.baseline_sector = dict(sales_dom)
            self.baseline_imp = sales_imp
        self.sector_factor = {s: float(np.clip(0.15 * (v / max(self.baseline_sector.get(s, v), 1e-6) - 1), -0.06, 0.06))
                              for s, v in sales_dom.items()}
        # the economy adapts: baselines follow sales over ~10 years, so market shifts are transitions, not permanent shocks
        for s, v in sales_dom.items():
            b = self.baseline_sector.get(s, v)
            self.baseline_sector[s] = b + (v - b) / 120
        self.baseline_imp += (sales_imp - self.baseline_imp) / 120
        self.import_adj = float(np.clip(0.15 * (sales_imp / max(self.baseline_imp, 1e-6) - 1), -0.05, 0.05))
        # owning better / newer products than the market average nudges happiness
        bonus = np.zeros(sim.pop.capacity)
        for m in MARKET_KEYS:
            prods = self.in_market(m)
            if not prods:
                continue
            q = np.full(len(self.products), np.nan)
            for p in prods:
                q[p.id] = p.quality + 0.3 * p.novelty
            own = self.owns[m][adults]
            val = np.where(own >= 0, q[np.maximum(own, 0)], np.nan)
            mean = np.nanmean(val) if np.isfinite(val).any() else 0.0
            bonus[adults] += np.nan_to_num(val - mean) / len(MARKET_KEYS)
        self.happy_bonus = bonus

    # ------------------------------------------------------------------ views
    def bonus_for(self, sim, idx: np.ndarray) -> np.ndarray:
        b = getattr(self, "happy_bonus", None)
        if b is None or len(b) < sim.pop.capacity:
            nb = np.zeros(sim.pop.capacity)
            if b is not None:
                nb[: len(b)] = b
            self.happy_bonus = b = nb
        return b[idx]

    def owned_by(self, sim, i: int) -> dict:
        self.ensure_owns(sim)
        out = {}
        for m in MARKET_KEYS:
            pid = int(self.owns[m][i])
            if pid >= 0:
                out[m] = self.products[pid].name
        return out

    def snapshot(self, sim) -> dict:
        return dict(
            markets=[dict(key=m, label=v["label"], icon=v["icon"], products=[p.to_dict() for p in self.in_market(m)])
                     for m, v in MARKETS.items()],
            launches=self.launches[-8:][::-1], green=round(self.green, 3),
            all_products=[dict(id=p.id, name=p.name, market=p.market, color=p.color) for p in self.products])


def owns_text(sim, i: int) -> str:
    own = sim.markets.owned_by(sim, i)
    bits = []
    for m, label in (("transport", "gets around by"), ("phones", "phone"), ("energy", "home heating"), ("media", "watches")):
        if m in own:
            bits.append(f"{label}: {own[m]}")
    return "; ".join(bits)
